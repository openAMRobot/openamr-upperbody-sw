# SPDX-License-Identifier: MIT
"""How a scenario run ends when it was blocked. No ROS import.

BLOCKED means a prerequisite was missing before anything failed. A run that recorded a failed check and was then blocked
has failed: the failed check comes first and the block is kept in the text, so the cause is not hidden behind the block.
"""


def blocked_outcome(failures, reason):
    """-> (result, reason) for a run that raised Blocked after `failures` (the log's failed checks) were recorded."""
    if failures:
        return "FAIL", "; ".join(failures) + f"; then blocked: {reason}"
    return "BLOCKED", reason
