# State of the task manager, published on task_manager/status (docs/12_TASK_MANAGER.md).
builtin_interfaces/Time stamp
uint32 sequence
string manager_state             # IDLE | RUNNING | HOLD
string load_state                # UNKNOWN | EMPTY | LOADED
string mission_id                # running mission, or the last one that ran
string mission_state             # QUEUED | RUNNING | SUCCEEDED | FAILED | CANCELLED, or empty
uint32 task_index                # 0-based
uint32 task_count
string task_type
string task_state                # PENDING | UNDOCKING | RUNNING | CANCELLING | SUCCEEDED | FAILED | CANCELLED
string step                      # state of the running action, from its feedback
string message
string[] queued_ids
