"""Not an implementation.

Bench display of drone reports lives in the operator repo (`capture/downlink.py`).
ROAREE already fuses UDP 47010. Do not add a second fusion listener here.
"""

raise ImportError(
    "Downlink display lives in the operator repo. Fusion stays in roaree."
)
