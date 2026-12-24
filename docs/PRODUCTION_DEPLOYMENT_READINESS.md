# Production Deployment Readiness

## Current application boundaries

The browser experience is a static HTML/CSS/JavaScript client served by `web/server.py`. That Python standard-library server also exposes read-only experiment, summary, coverage, and replay APIs. The frontend calls those APIs on the same origin. It does not use WebSockets or SSE and does not call Convex or Daytona directly.

The Python simulation and Daytona adapter are separate from browser rendering. Daytona is an optional server-side execution adapter. Convex persistence is optional in Python and has a separate TypeScript backend. Sentry is optional server-side instrumentation. None of those optional integrations is required to view an existing replay.

```mermaid
flowchart LR
  Browser[Browser: landing, experiment comparison, replay canvas]
  Pages[GitHub Pages: static site and generated JSON]
  Outputs[(Recorded simulation files)]
  Archive[(68 MB compressed real evaluation bundle)]
  Build[GitHub Actions static export]
  Sim[Python simulation and evaluation CLI]
  Daytona[Daytona remote sandbox API]
  Convex[Convex experiment persistence]
  Sentry[Sentry server-side diagnostics]

  Browser -->|HTTPS, read-only JSON| Pages
  Archive --> Build
  Build -->|extract real frames and generate static API data| Pages
  Sim -->|creates reports and run logs| Outputs
  Outputs -->|packaged for public replay| Archive
  Sim -. optional remote run .-> Daytona
  Sim -. optional persistence .-> Convex
  Sim -. optional exception events .-> Sentry
```

## Selected free hosting path

| Component | Proposed service | Production status |
| --- | --- | --- |
| Frontend and read-only replay data | GitHub Pages for the existing public repository | Workflow prepared; not published pending approval to push and enable Pages |
| Build | GitHub Actions on the public repository | Workflow prepared; standard runners are free for public repositories |
| Evaluation artifacts | `deploy/evaluation-data.tar.gz`, extracted and converted to JSON during the Pages build | Real local dataset packaged; sensitive-pattern scan found no credentials |
| Convex | Existing Convex cloud backend, only if production experiment writes are needed | Not used by the browser replay; no production deployment is configured |
| Remote execution | Daytona API, called by the Python adapter only | Not exposed by the deployed replay site; no production secret is needed |
| Error reporting | Sentry from Python server code only | Optional; not used by the static replay site |

The browser reads generated, read-only JSON on the same GitHub Pages origin. No CORS configuration or runtime secret is needed. The Python simulation and evaluation CLI remain the source of new simulation outputs; the public Pages deployment only presents the real recorded campaign and does not claim to run a live simulation.

## Data and refresh behavior

The local evaluation set contains 688 files and 399,950,926 bytes, mostly recorded JSONL frames. It compresses to 68,174,460 bytes. The static export generated 159,084,719 bytes of site data, below GitHub Pages' documented 1 GB site limit. The artifact scan found zero credential-like matches. `.env` files remain ignored.

The Pages workflow extracts the checked-in compressed artifact bundle, uses the Python adapter to generate static JSON for the landing page, experiment table, and all 65 replays, then publishes it. New evaluations require refreshing the bundle and publishing a new site revision. No runtime disk or Python API host is required for the current read-only experience.

## Free-tier limits and account gate

- GitHub Pages is available at no charge for public repositories on GitHub Free. Standard GitHub Actions runners are free for public repositories. The published site limit is 1 GB and the documented soft bandwidth limit is 100 GB/month. [GitHub Pages availability](https://docs.github.com/en/pages/getting-started-with-github-pages/creating-a-github-pages-site), [Pages limits](https://docs.github.com/en/enterprise-cloud%40latest/pages/getting-started-with-github-pages/github-pages-limits)
- This repository is public. Publishing requires a repository maintainer to select **Settings â†’ Pages â†’ GitHub Actions** once. The workflow does not create a paid service or require a payment method. [Pages workflow setup](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages)
- Daytona is pay-as-you-go, but no Daytona sandbox is launched by the static site. Convex is not needed for the read-only replay UI. [Daytona pricing](https://www.daytona.io/pricing), [Daytona billing](https://www.daytona.io/docs/billing)

The free plan can be rate-limited or taken offline if the documented Pages usage limits are exceeded. This architecture has no automatic usage billing configured.

## Security and operational notes

- `.env` and `.env.local` are ignored. No provider credential is needed by the Pages build or browser.
- Static data exports only the public response shapes already returned by `web/server.py`, not machine paths or environment contents.
- The public site is read-only and does not accept uploads or start simulations.
- Daytona execution stays outside the public browser app. There is no deployed live execution endpoint.
- The static export includes real data and does not fall back to fabricated demo values.
- There is no public live-simulation transport. The current public-facing capability is recorded simulation replay, and the application copy says so.

## Local verification completed

- The static export built all 65 replay records and 159,084,719 bytes of JSON and frontend assets.
- Chromium loaded the generated project-path site locally: landing data showed 65 runs, the replay loaded 65 run choices and played, experiment inspection showed 65 replay links, and no browser errors occurred.
- Chromium responsive checks passed at all eight viewports in [MOBILE_RESPONSIVENESS_AUDIT.md](MOBILE_RESPONSIVENESS_AUDIT.md).
- Public Pages URL and production access remain unverified because the publishing workflow has not been pushed or enabled.

## Required owner action

Authorize pushing the prepared files to `main`, one file per commit, and enable GitHub Pages with the GitHub Actions source in repository Settings. The workflow will then build and deploy the site. Verify its emitted URL and live replay routes before reporting a public URL.
