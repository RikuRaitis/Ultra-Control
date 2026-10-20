# Application settings

- Store every new persistent application setting in the repository-root `settings.json`.
- Load settings at application startup through `denso_robot_ui/config.py`, and save editable UI settings on application exit.
- Wire new UI settings into both loading and saving; do not introduce another preferences file or registry storage.
- Keep transient robot state (connection, motor state and commanded targets) out of saved preferences.
- Preserve unrelated settings when saving and use atomic file replacement.
