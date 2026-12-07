# Application settings

- Store every new persistent application setting in the repository-root `settings.json`.
- Load settings at application startup through `denso_robot_ui/config.py`, and save editable UI settings on application exit.
- Wire new UI settings into both loading and saving; do not introduce another preferences file or registry storage.
- Keep transient robot state (connection, motor state and commanded targets) out of saved preferences.
- Preserve unrelated settings when saving and use atomic file replacement.

# UI text

- Use the terms in `UiTerms.md` (industrial-robot, CNC and plotter usage) for every UI text.
- When a requested UI text uses a term that is not the usual one in robotics, CNC or plotting, propose the usual term and say why before using it. Add agreed terms to `UiTerms.md`.

# Git

- When asked to commit and push, commit on `main` and push to `origin/main` directly; do not create a feature branch unless asked.
