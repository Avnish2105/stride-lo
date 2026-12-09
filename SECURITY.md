# Security policy

stride-lo runs on robots, so a bug that makes it emit a *confidently wrong* factor is treated
as a safety issue, not only a bug. An example is a tight covariance on a wrong pose that no
check rejects.

## Reporting

Please report security and safety issues privately through GitHub's
**Report a vulnerability** button (Security tab → Advisories), not in a public issue.
Include the commit, the config, and if possible a bag or a `lo_replay` command that
reproduces the issue.

Regular bugs and accuracy problems go to the public issue tracker.

## Supported versions

Until the first tagged release, only the `main` branch is supported.
