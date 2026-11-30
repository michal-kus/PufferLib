#include "box2d/box2d.h"
#include "raylib.h"
typedef float obs_t;
#include "pufferenv.h"

#define NUM_ATNS 4
#define ACT_SIZES {2, 2, 2, 2}
#define OBS_SIZE 12

// Metres, with positive y pointing down.
enum {
    TORSO, LEFT_THIGH, LEFT_SHIN, LEFT_FOOT, LEFT_ARM, LEFT_FOREARM,
    RIGHT_THIGH, RIGHT_SHIN, RIGHT_FOOT, RIGHT_ARM, RIGHT_FOREARM, HEAD, BODY_COUNT
};

struct Log { float perf, score, episode_length, n; };
struct Env {
    Log log;
    Agent agents[1];
    int tag, boundary_reached, num_agents, tick;
    unsigned int rng;
    b2WorldId world;
    b2BodyId bodies[BODY_COUNT];
    b2JointId joints[BODY_COUNT];
    b2Transform start[BODY_COUNT];
    b2ShapeId fall_shapes[4];
    Texture2D head;
    int rendering;
};

static const int parent[BODY_COUNT] = {-1, TORSO, LEFT_THIGH, LEFT_SHIN, TORSO, LEFT_ARM,
    TORSO, RIGHT_THIGH, RIGHT_SHIN, TORSO, RIGHT_ARM, TORSO};
static const float length[BODY_COUNT] = {-.55f, .46f, .45f, .17f, .29f, .26f,
    .46f, .45f, .17f, .29f, .26f, -.15f};
static const float initial_angle[BODY_COUNT] = {.036f, -.20f, .08f, -PI/2, .22f, -.43f,
    .20f, .40f, -PI/2, -.22f, -.87f, .036f};
static const float lower[] = {-1.3f, 0, -2.4f, -1.4f, -2.2f};
static const float upper[] = {1.3f, 2.3f, -1.0f, 1.4f, 0};

static b2Vec2 bone_end(int i) {
    return (b2Vec2){0, length[i]};
}

static void observe(Env* env) {
    float* obs = env->agents[0].observations;
    obs[0] = b2Rot_GetAngle(b2Body_GetRotation(env->bodies[TORSO]));
    for (int i = LEFT_THIGH; i < BODY_COUNT; i++) {
        obs[i] = b2RevoluteJoint_GetAngle(env->joints[i]);
    }
}

void puf_init(Env* env, Dict* kwargs) {
    env->num_agents = 1;
    b2WorldDef world = b2DefaultWorldDef();
    world.gravity = (b2Vec2){0, 9.81f};
    world.enableSleep = false;
    env->world = b2CreateWorld(&world);
    if (B2_IS_NULL(env->world)) {
        fprintf(stderr, "Ragdoll ran out of Box2D worlds. Reduce vec.total_agents.\n");
        exit(EXIT_FAILURE);
    }

    b2BodyDef body = b2DefaultBodyDef();
    b2ShapeDef shape = b2DefaultShapeDef();
    shape.material.friction = .8f;
    b2BodyId ground = b2CreateBody(env->world, &body);
    b2Polygon floor = b2MakeOffsetBox(10000, 1, (b2Vec2){0, 1}, b2Rot_identity);
    b2CreatePolygonShape(ground, &shape, &floor);

    body.type = b2_dynamicBody;
    body.angularDamping = .15f;
    shape.filter.groupIndex = -1; // Runner parts collide with the ground.
    for (int i = TORSO; i < BODY_COUNT; i++) {
        int p = parent[i];
        b2Vec2 anchor = {0, 0};
        if (i != TORSO && i != LEFT_THIGH && i != RIGHT_THIGH) {
            anchor = bone_end(p);
        }
        body.position = i == TORSO ? (b2Vec2){0, -.95f} : b2TransformPoint(env->start[p], anchor);
        body.rotation = b2MakeRot(initial_angle[i]);
        env->start[i] = (b2Transform){body.position, body.rotation};
        env->bodies[i] = b2CreateBody(env->world, &body);

        shape.density = i == TORSO ? 65.0f : 25.0f;
        if (i == HEAD) {
            b2Circle head = {bone_end(i), .13f};
            env->fall_shapes[1] = b2CreateCircleShape(env->bodies[i], &shape, &head);
        } else {
            b2Capsule bone = {{0, 0}, bone_end(i), i == TORSO ? .04f : .026f};
            b2ShapeId bone_shape = b2CreateCapsuleShape(env->bodies[i], &shape, &bone);
            if (i == TORSO) env->fall_shapes[0] = bone_shape;
            if (i == LEFT_FOREARM || i == RIGHT_FOREARM) {
                b2Circle hand = {bone_end(i), .035f};
                env->fall_shapes[i == LEFT_FOREARM ? 2 : 3] =
                    b2CreateCircleShape(env->bodies[i], &shape, &hand);
            }
        }

        if (i == TORSO) continue;
        b2RevoluteJointDef joint = b2DefaultRevoluteJointDef();
        joint.base.bodyIdA = env->bodies[p];
        joint.base.bodyIdB = env->bodies[i];
        joint.base.localFrameA = (b2Transform){anchor, b2Rot_identity};
        joint.base.localFrameB = (b2Transform){{0, 0}, b2Rot_identity};
        joint.enableLimit = true;
        int limb_joint = (i - LEFT_THIGH)%5;
        joint.lowerAngle = i == HEAD ? -.9f : lower[limb_joint];
        joint.upperAngle = i == HEAD ? .9f : upper[limb_joint];
        env->joints[i] = b2CreateRevoluteJoint(env->world, &joint);
    }
}

void puf_reset(Env* env) {
    env->tick = 0;
    for (int i = 0; i < BODY_COUNT; i++) b2Body_Disable(env->bodies[i]);
    for (int i = 0; i < BODY_COUNT; i++) {
        b2BodyId body = env->bodies[i];
        b2Body_SetTransform(body, env->start[i].p, env->start[i].q);
        b2Body_Enable(body);
        b2Body_SetLinearVelocity(body, (b2Vec2){0, 0});
        b2Body_SetAngularVelocity(body, 0);
    }
    observe(env);
}

static void apply_torque(Env* env, int i, float torque) {
    b2Body_ApplyTorque(env->bodies[parent[i]], -torque, true);
    b2Body_ApplyTorque(env->bodies[i], torque, true);
}

static bool fallen(Env* env) {
    for (int i = 0; i < 4; i++) {
        b2ContactData contact;
        if (!b2Shape_GetContactData(env->fall_shapes[i], &contact, 1)) continue;
        for (int p = 0; p < contact.manifold.pointCount; p++) {
            b2ManifoldPoint point = contact.manifold.points[p];
            if (point.separation <= 0 || point.normalImpulse > 0) return true;
        }
    }
    return false;
}

void puf_step(Env* env) {
    Agent* agent = &env->agents[0];
    if (env->rendering && IsKeyDown(KEY_LEFT_SHIFT)) {
        int keys[] = {KEY_Q, KEY_W, KEY_O, KEY_P};
        for (int i = 0; i < NUM_ATNS; i++) agent->actions[i] = IsKeyDown(keys[i]);
    }
    float thigh = agent->actions[0] - agent->actions[1];
    float calf = agent->actions[2] - agent->actions[3];
    float start = b2Body_GetPosition(env->bodies[TORSO]).x;
    for (int side = 0; side < 2; side++) {
        int hip = side ? RIGHT_THIGH : LEFT_THIGH;
        int sign = side ? -1 : 1;
        apply_torque(env, hip, 18.0f*sign*thigh);
        apply_torque(env, hip+1, 10.0f*sign*calf);
        apply_torque(env, hip+2, -1.0f*sign*calf);
        apply_torque(env, hip+3, -2.0f*sign*thigh);
    }
    b2World_Step(env->world, 1.0f/60.0f, 4);
    env->tick++;

    float distance = b2Body_GetPosition(env->bodies[TORSO]).x;
    agent->rewards[0] = distance - start;
    agent->terminals[0] = fallen(env);
    if (agent->terminals[0]) {
        env->log.score += distance;
        env->log.perf += distance;
        env->log.episode_length += env->tick;
        env->log.n++;
        puf_reset(env);
    } else observe(env);
}

static Vector2 screen_pos(float hip_x, b2Vec2 pos) {
    return (Vector2){320 + 150*(pos.x - hip_x), 350 + 150*pos.y};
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
    float hip_x = b2Body_GetPosition(env->bodies[TORSO]).x;
    int metre = (int)floorf(hip_x);
    for (int m = metre - 2; m <= metre + 4; m++) {
        int x = (int)screen_pos(hip_x, (b2Vec2){(float)m, 0}).x;
        DrawLine(x, 350, x, 358, LIGHTGRAY);
        DrawText(TextFormat("%d m", m), x, 360, 14, LIGHTGRAY);
    }
    for (int i = BODY_COUNT - 1; i >= 0; i--) {
        b2BodyId body = env->bodies[i];
        Vector2 start = screen_pos(hip_x, b2Body_GetPosition(body));
        Vector2 end = screen_pos(hip_x, b2Body_GetWorldPoint(body, bone_end(i)));
        DrawLineEx(start, end, 6, i >= RIGHT_THIGH && i <= RIGHT_FOREARM ? DARKGRAY : RAYWHITE);
    }
    b2BodyId head_body = env->bodies[HEAD];
    Vector2 head = screen_pos(hip_x, b2Body_GetWorldPoint(head_body, bone_end(HEAD)));
    DrawTexturePro(env->head, (Rectangle){0, 0, 128, 128},
                   (Rectangle){head.x, head.y, 44, 44}, (Vector2){22, 22},
                   b2Rot_GetAngle(b2Body_GetRotation(head_body))*RAD2DEG, WHITE);
    DrawText("Hold Shift to play    Q/W thighs    O/P calves", 16, 16, 18, RAYWHITE);
    EndDrawing();
    puf_web_vsync();
}

void puf_close(Env* env) {
    b2DestroyWorld(env->world);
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
