# Saarthi engineering notes

- Keep the professor demo deterministic, single-drone, and light enough for an 8 GB laptop GPU.
- Use SI units internally.
- Preserve the FSM state/event names because they are part of the Automata-course deliverable.
- Never add Isaac assets, caches, trained models, or generated logs to Git.
- Use the detected Isaac Sim bundled Python through the batch launchers; do not depend on global PATH.
- Unit-test pure autonomy, mission, controller, detector, and metrics code without launching Kit.
- Treat simulator smoke and full-mission acceptance tests as separate, explicitly requested integration runs.

