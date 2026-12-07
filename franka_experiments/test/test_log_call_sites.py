"""No call site logs at two severities: rclpy raises 'Logger severity cannot be changed between calls' the second
time a call site logs at another severity, and the node dies (7/12/2026: the pick & place commander's
`(get_logger().warn if warn else get_logger().info)(line)` killed the task at its first WARN phase summary; the
MPC then braked, waiting for the preview, and the robot stood still)."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1] / 'franka_experiments'
# (logger.warn if c else logger.info)(...) and the like: one call, two severities
PATTERN = re.compile(r'\(\s*[\w.()]*\.(?:debug|info|warn|warning|error|fatal)\s+if\s+.+?\s+else\s+'
                     r'[\w.()]*\.(?:debug|info|warn|warning|error|fatal)\s*\)\s*\(')
# Safe: ThrottledLogger dispatches to the rclpy logger from one line per severity; the voice terminal prints
SAFE = ('summary_log.', 'TERM.')


def test_no_call_site_logs_at_two_severities():
    found = []
    for path in sorted(ROOT.rglob('*.py')):
        for number, line in enumerate(path.read_text().splitlines(), 1):
            if PATTERN.search(line) and not any(safe in line for safe in SAFE):
                found.append(f'{path.relative_to(ROOT)}:{number}: {line.strip()}')
    assert not found, 'one call, two severities (split into separate calls):\n' + '\n'.join(found)
