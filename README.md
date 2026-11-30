[![Discord](https://dcbadge.limes.pink/api/server/puffer?style=plastic)](https://discord.gg/puffer)
[![Twitter](https://img.shields.io/twitter/url/https/twitter.com/cloudposse.svg?style=social&label=Follow%20%40jsuarez)](https://twitter.com/jsuarez)

PufferLib is a fast and sane reinforcement learning library that can train tiny, super-human models in seconds. The included learning algorithm, hyperparameter tuning, and simulation methods are the product of our own research. All our tools are free and open source. Need a high performance environment for your application? We build them professionally and offer training + extended support. Contact jsuarez🐡puffer🐡ai.

All of our documentation is hosted at [puffer.ai](https://puffer.ai "PufferLib Documentation"). @jsuarez5341 on [Discord](https://discord.gg/puffer) for support. Post there before opening issues. We're always looking for new contributors!

## Ocean Ragdoll

`ragdoll` is an original stickman runner inspired by QWOP. Build it with
`./build.sh ragdoll --cpu`, then run `./ragdoll` and hold **Left Shift** to play.

- **Physics.** Ragdoll reuses the Box2D dependency from Impulse Wars. Keys apply torque to rigid-body joints while held. The pufferfish head has a circular collider and swings on an unpowered neck hinge with angle limits. The sprite is drawn over the circle.
- **Controls.** The agent sends four binary values in `[Q, W, O, P]` order. **Q** drives the right thigh forward and the left thigh back. **W** reverses that. **O** bends the left knee and straightens the right. **P** reverses that. The hips also drive the opposite arm swing, and the knee inputs drive the ankles. You can combine a hip key with a knee key. Opposing keys on the same pair cancel.
- **Falls and reward.** The run ends when the head, torso, or either hand touches the ground. Knees can touch. The reward is signed forward distance per step.
- **Training for a running gait.** A reward to try is forward distance with a small per-step cost, so creeping only pays once the runner picks up speed. Add a small bonus for alternating footfalls while moving forward, and a small penalty for sustained knee contact to discourage dragging a leg. Compare average speed and left/right step balance alongside distance. The current reward is signed forward distance alone.
- **QWOP license.** Bennett Foddy's game is marked “All Rights Reserved.” This implementation uses original simulation code and PufferLib artwork. [Official QWOP page](https://foddy.net/legacy/Athletics.html)
- **Can an LLM do it?** Codex implemented the environment and verified it with scripted inputs. The agent receives 12 angles, including the neck angle. Live LLM play has yet to be tested.

## Star to puff up the project!

<a href="https://star-history.com/#pufferai/pufferlib&Date">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/svg?repos=pufferai/pufferlib&type=Date&theme=dark" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/svg?repos=pufferai/pufferlib&type=Date" />
   <img alt="Star History Chart" src="https://api.star-history.com/svg?repos=pufferai/pufferlib&type=Date" />
 </picture>
</a>
