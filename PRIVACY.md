# Privacy notice

MOSAIC is a local research application by default. It does not require an account, and local simulation and replay do not need a network connection. The local web server binds to `127.0.0.1` and reads saved campaign artifacts without a write API.

## Optional integrations

- **Sentry:** when a valid `SENTRY_DSN` is configured and `SENTRY_ENABLED` is not disabled, unexpected CLI exceptions and allowlisted operational context may be sent to the configured Sentry project. Context is scrubbed for sensitive field names, breadcrumbs are disabled, request bodies are not attached, and tracing defaults to zero. Remote delivery has been verified for this repository (`event_id daeed2a807544299af611ce0ab8448e3`).
- **Convex:** when a deployment URL is configured, experiment identifiers, scenario/seed metadata, status, metrics, and artifact references can be sent to that deployment. The current Convex functions do not implement authentication and are intended for local/research use.
- **Daytona:** an opt-in remote run sends the allowlisted MOSAIC source and experiment configuration to a Daytona sandbox and retrieves generated artifacts. Real remote execution is currently unverified.

The maintainers do not operate a hosted MOSAIC service through this repository. Each optional provider processes data under its own terms and privacy policy. Do not configure these services with personal or confidential data unless you have reviewed the provider and deployment settings.

## Local artifacts

Simulation logs may include detailed synthetic sensor observations, estimates, plans, and simulation ground truth for evaluation. The frontend does not upload them. `outputs/` is ignored by Git; review generated artifacts before sharing them.

## Contact

For privacy questions, contact the maintainer through [the repository owner's GitHub profile](https://github.com/opeblow).
