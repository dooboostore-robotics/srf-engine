# Security Policy

## Supported versions

Only the `main` branch is supported. Security fixes are made on `main`; there are no maintained release branches.

| Version | Supported |
|---|---|
| `main` | Yes |
| anything else | No |

## Reporting a vulnerability

Please report vulnerabilities **privately**, not in public issues, pull requests or discussions.

1. Go to the [Security tab](https://github.com/dooboostore-robotics/srf-engine/security) of this repository.
2. Click **Report a vulnerability** to open a private security advisory
   ([direct link](https://github.com/dooboostore-robotics/srf-engine/security/advisories/new)).
3. Describe the issue, the affected component and version (commit), how to reproduce it, and its impact.

If private reporting is not available, open an issue that asks the maintainers for a private contact —
without any details of the vulnerability — or contact the maintainers through the
[dooboostore-robotics](https://github.com/dooboostore-robotics) GitHub organization.

We will acknowledge the report, keep you informed while we investigate, and credit you in the advisory unless you
prefer otherwise. Please give us a reasonable time to release a fix before disclosing the issue publicly.

Keep in mind that srf robots run real hardware: a vulnerability that allows remote control or code execution
(for example through the peer network or the web viewer) can have physical consequences.
