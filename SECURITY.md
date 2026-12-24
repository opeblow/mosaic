# Security policy

## Supported versions

Security fixes are currently made against the latest state of the `main` branch. There are no separately supported release branches yet.

## Reporting a vulnerability

Please do not publish exploit details, private data, or an unpatched vulnerability in a public issue. Use GitHub's private vulnerability reporting for this repository if enabled. If that option is unavailable, contact the maintainer through [the repository owner's GitHub profile](https://github.com/opeblow). Include affected files or versions, impact, and a minimal reproduction where safe.

## Credential handling

- Store Daytona, Sentry, and deployment credentials in local environment variables or an approved secret manager.
- `.env` and `.env.*` are ignored; `.env.example` must contain placeholders only.
- Never include credentials in logs, screenshots, experiment artifacts, tests, issues, or pull requests.
- The Daytona adapter uploads only its explicit source allowlist and does not upload `.env` files.
- Convex functions are currently unauthenticated and intended for local/research use. Do not expose them as a public multi-user service without adding and verifying authorization.

## Data and runtime boundaries

Local evaluation artifacts can contain detailed simulation state and ground truth. Treat them as research data and review them before sharing. Sentry is optional; configure a DSN only when event delivery is intended. Daytona and hosted Convex are optional services and must not be required by ordinary CI.

## Disclosure

Maintainers will acknowledge reports when practical, investigate reproducible issues, and coordinate a fix and disclosure timeline with the reporter. No response-time guarantee is made for this research repository.
