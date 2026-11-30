#include <math.h>
#include "raylib.h"
#include "raymath.h"
typedef float obs_t;
#include "pufferenv.h"

#define NUM_ATNS 4
#define ACT_SIZES {2, 2, 2, 2}
#define OBS_SIZE 11
#define SUBSTEP_DT (1.0f/120.0f)

// World coordinates are in metres, with y increasing downward.
enum { HIP, SHOULDER, LEFT_KNEE, LEFT_ANKLE, LEFT_TOE, LEFT_ELBOW, LEFT_HAND,
       RIGHT_KNEE, RIGHT_ANKLE, RIGHT_TOE, RIGHT_ELBOW, RIGHT_HAND, POINTS };

struct Log { float perf, score, episode_length, n; };
struct Env {
    Log log;
    Agent agents[1];
    int tag, boundary_reached, num_agents, tick;
    unsigned int rng;
    Vector2 pos[POINTS], prev[POINTS];
    Texture2D head;
    int rendering;
};

// From shoulder to hip, then thigh, shin, foot, upper arm and forearm on each side.
static const int parent[POINTS] = {SHOULDER, -1, HIP, LEFT_KNEE, LEFT_ANKLE,
    SHOULDER, LEFT_ELBOW, HIP, RIGHT_KNEE, RIGHT_ANKLE, SHOULDER, RIGHT_ELBOW};
static const float length[POINTS] = {.55f, 0, .46f, .45f, .17f, .29f, .26f,
    .46f, .45f, .17f, .29f, .26f};
static const float inv_mass[POINTS] = {.24f, .20f, .65f, 1, 2, 1.4f, 2,
    .65f, 1, 2, 1.4f, 2};

static float wrap_angle(float x) { return remainderf(x, 2*PI); }

static Vector2 head_center(Env* env) {
    Vector2 up = Vector2Subtract(env->pos[SHOULDER], env->pos[HIP]);
    return Vector2Add(env->pos[SHOULDER], Vector2Scale(up, .27f));
}

// Signed angle from the incoming bone to the outgoing one.
static float joint_angle(Env* env, int end) {
    int pivot = parent[end];
    int root = pivot == SHOULDER ? HIP : parent[pivot];
    Vector2 a = Vector2Subtract(env->pos[pivot], env->pos[root]);
    Vector2 b = Vector2Subtract(env->pos[end], env->pos[pivot]);
    float angle = atan2f(a.x*b.y - a.y*b.x, Vector2DotProduct(a, b));
    return pivot == SHOULDER ? wrap_angle(angle - PI) : angle;
}

static void observe(Env* env) {
    float* obs = env->agents[0].observations;
    Vector2 torso = Vector2Subtract(env->pos[SHOULDER], env->pos[HIP]);
    obs[0] = atan2f(torso.x, -torso.y);
    for (int i = LEFT_KNEE; i < POINTS; i++) obs[i - 1] = joint_angle(env, i);
}

void puf_init(Env* env, Dict* kwargs) {
    env->num_agents = 1;
}

void puf_reset(Env* env) {
    env->tick = 0;
    env->pos[HIP] = (Vector2){0, -.95f};
    env->pos[SHOULDER] = (Vector2){.02f, -1.50f};
    for (int i = LEFT_KNEE; i < POINTS; i++) {
        int side = i < RIGHT_KNEE ? 1 : -1;
        float angles[] = {.20f*side, -.24f + .16f*side, PI/2,
                          -.22f*side, .65f - .22f*side};
        float angle = angles[(i - LEFT_KNEE)%5];
        Vector2 bone = {length[i]*sinf(angle), length[i]*cosf(angle)};
        env->pos[i] = Vector2Add(env->pos[parent[i]], bone);
    }
    memcpy(env->prev, env->pos, sizeof(env->pos));
    observe(env);
}

static void fix_length(Env* env, int i) {
    int p = parent[i];
    Vector2 delta = Vector2Subtract(env->pos[i], env->pos[p]);
    float dist = fmaxf(Vector2Length(delta), .0001f);
    Vector2 shift = Vector2Scale(delta, (1 - length[i]/dist)/(inv_mass[i] + inv_mass[p]));
    env->pos[i] = Vector2Subtract(env->pos[i], Vector2Scale(shift, inv_mass[i]));
    env->pos[p] = Vector2Add(env->pos[p], Vector2Scale(shift, inv_mass[p]));
}

// The angle gradients convert torque into forces on the three particles.
static void move_joint(Env* env, int i, float torque, float lower, float upper) {
    int p = parent[i], r = p == SHOULDER ? HIP : parent[p];
    Vector2 a = Vector2Subtract(env->pos[p], env->pos[r]);
    Vector2 b = Vector2Subtract(env->pos[i], env->pos[p]);
    Vector2 gr = Vector2Scale((Vector2){-a.y, a.x}, 1/fmaxf(Vector2LengthSqr(a), .0001f));
    Vector2 gi = Vector2Scale((Vector2){-b.y, b.x}, 1/fmaxf(Vector2LengthSqr(b), .0001f));
    Vector2 gp = Vector2Negate(Vector2Add(gr, gi));
    float mass = inv_mass[r]*Vector2LengthSqr(gr) + inv_mass[p]*Vector2LengthSqr(gp)
               + inv_mass[i]*Vector2LengthSqr(gi);
    float angle = joint_angle(env, i);
    float limit_error = fminf(fmaxf(angle, lower), upper) - angle;
    float shift = torque*SUBSTEP_DT*SUBSTEP_DT + 0.5f*limit_error/mass;
    env->pos[r] = Vector2Add(env->pos[r], Vector2Scale(gr, shift*inv_mass[r]));
    env->pos[p] = Vector2Add(env->pos[p], Vector2Scale(gp, shift*inv_mass[p]));
    env->pos[i] = Vector2Add(env->pos[i], Vector2Scale(gi, shift*inv_mass[i]));
}

static bool fallen(Env* env, float ground_contact_y) {
    return env->pos[HIP].y >= -.03f || env->pos[SHOULDER].y >= -.03f ||
           head_center(env).y >= -.13f || env->pos[LEFT_HAND].y >= ground_contact_y ||
           env->pos[RIGHT_HAND].y >= ground_contact_y;
}

void puf_step(Env* env) {
    Agent* agent = &env->agents[0];
    if (env->rendering && IsKeyDown(KEY_LEFT_SHIFT)) {
        int keys[] = {KEY_Q, KEY_W, KEY_O, KEY_P};
        for (int i = 0; i < NUM_ATNS; i++) agent->actions[i] = IsKeyDown(keys[i]);
    }
    float thigh = agent->actions[0] - agent->actions[1];
    float calf = agent->actions[2] - agent->actions[3];
    float start = env->pos[HIP].x;
    const float ground_contact_y = -.025f;
    for (int sub = 0; sub < 2; sub++) {
        for (int i = 0; i < POINTS; i++) {
            Vector2 pos = env->pos[i];
            Vector2 velocity = Vector2Scale(Vector2Subtract(pos, env->prev[i]), .975f);
            env->prev[i] = pos;
            env->pos[i] = Vector2Add(pos, velocity);
            env->pos[i].y += 9.81f*SUBSTEP_DT*SUBSTEP_DT;
        }
        for (int side = 0; side < 2; side++) {
            int k = side ? RIGHT_KNEE : LEFT_KNEE;
            int sign = side ? -1 : 1;
            move_joint(env, k, 85.0f*sign*thigh, -1.3f, 1.3f);
            move_joint(env, k+1, 55.0f*sign*calf, 0.0f, 2.3f);
            move_joint(env, k+2, -8.0f*sign*calf, -2.4f, -1.0f);
            move_joint(env, k+3, -12.0f*sign*thigh, -1.4f, 1.4f);
            move_joint(env, k+4, 0.0f, -2.2f, 0.0f);
        }
        for (int pass = 0; pass < 5; pass++) {
            for (int i = 0; i < POINTS; i++) {
                if (i != SHOULDER) fix_length(env, i);
            }
            for (int i = LEFT_KNEE; i < POINTS; i++) {
                if (env->pos[i].y < ground_contact_y) continue;
                env->pos[i].y = ground_contact_y;
                env->pos[i].x += .4f*(env->prev[i].x - env->pos[i].x);
            }
        }
        // Ground contact absorbs vertical velocity while preserving horizontal friction.
        for (int i = LEFT_KNEE; i < POINTS; i++) {
            if (env->pos[i].y == ground_contact_y) env->prev[i].y = env->pos[i].y;
        }
        if (fallen(env, ground_contact_y)) break;
    }
    env->tick++;
    agent->rewards[0] = env->pos[HIP].x - start;
    agent->terminals[0] = fallen(env, ground_contact_y);
    if (agent->terminals[0]) {
        env->log.score += env->pos[HIP].x;
        env->log.perf += env->pos[HIP].x;
        env->log.episode_length += env->tick;
        env->log.n++;
        puf_reset(env);
    } else observe(env);
}

static Vector2 screen_pos(Env* env, Vector2 pos) {
    return (Vector2){320 + 150*(pos.x - env->pos[HIP].x), 350 + 150*pos.y};
}

void puf_render(Env* env) {
    if (!env->rendering) {
        InitWindow(800, 400, "Puffer Ragdoll");
        SetTargetFPS(60);
        env->head = LoadTexture("resources/shared/puffers_128.png");
        env->rendering = 1;
    }
    BeginDrawing();
    ClearBackground((Color){6, 24, 24, 255});
    DrawLine(0, 350, 800, 350, LIGHTGRAY);
    int metre = (int)floorf(env->pos[HIP].x);
    for (int m = metre - 2; m <= metre + 4; m++) {
        int x = (int)screen_pos(env, (Vector2){(float)m, 0}).x;
        DrawLine(x, 350, x, 358, LIGHTGRAY);
        DrawText(TextFormat("%d m", m), x, 360, 14, LIGHTGRAY);
    }
    for (int i = POINTS - 1; i >= 0; i--) {
        if (i == SHOULDER) continue;
        DrawLineEx(screen_pos(env, env->pos[parent[i]]), screen_pos(env, env->pos[i]),
                   6, i >= RIGHT_KNEE ? DARKGRAY : RAYWHITE);
    }
    Vector2 head = screen_pos(env, head_center(env));
    DrawTexturePro(env->head, (Rectangle){0, 0, 128, 128},
                   (Rectangle){head.x, head.y, 44, 44}, (Vector2){22, 22},
                   env->agents[0].observations[0]*RAD2DEG, WHITE);
    DrawText("Hold Shift to play    Q/W thighs    O/P calves", 16, 16, 18, RAYWHITE);
    EndDrawing();
    puf_web_vsync();
}

void puf_close(Env* env) {
    if (env->rendering) {
        UnloadTexture(env->head);
        CloseWindow();
    }
}

void puf_log(Log* log, Dict* out) {
    dict_set(out, "score", log->score);
    dict_set(out, "perf", log->perf);
    dict_set(out, "episode_length", log->episode_length);
    dict_set(out, "n", log->n);
}
