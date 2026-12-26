import { httpRouter } from "convex/server";
import { httpAction } from "./_generated/server";
import { api } from "./_generated/api";
import { SITE_ASSETS } from "./site_assets";

const http = httpRouter();
const PAGES_ORIGIN = "https://opeblow.github.io/mosaic";

const escapeHtml = (value: unknown): string =>
  String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");

http.route({
  pathPrefix: "/",
  method: "GET",
  handler: httpAction(async (ctx, request) => {
    const url = new URL(request.url);
    const path = url.pathname;

    if (path === "/ledger") {
      const rows = await ctx.runQuery(api.experiments.listExperiments, { limit: 50 });
      const completed = rows.filter((r) => r.status === "completed").length;
      const rowsHtml = rows
        .map(
          (r) =>
            `<tr><td><code>${escapeHtml(r.stableId)}</code></td><td>${escapeHtml(r.scenarioId)}</td><td>${escapeHtml(r.seed)}</td><td>${escapeHtml(r.status)}</td><td>${escapeHtml(r.nativeMode)}</td></tr>`,
        )
        .join("");
      const html = `<!doctype html>
<html lang="en"><head><meta charset="utf-8" /><meta name="viewport" content="width=device-width,initial-scale=1" />
<title>MOSAIC - Live Convex experiment ledger</title>
<style>body{background:#101113;color:#f2f2f0;font:15px/1.5 "Segoe UI",sans-serif;margin:0;padding:2rem;max-width:960px;margin-inline:auto}h1{font:600 1.5rem "Bahnschrift","Segoe UI",sans-serif;letter-spacing:.04em;margin:0 0 .25rem}p{color:#9a9a96}a{color:#e0a84c}table{width:100%;border-collapse:collapse;margin-top:1.5rem;font:13px Consolas,monospace}th,td{text-align:left;padding:.55rem .7rem;border-bottom:1px solid #2a2b2e}th{color:#9a9a96;font-weight:600}code{color:#e0a84c}.badge{display:inline-block;padding:.15rem .5rem;border:1px solid #2a2b2e;border-radius:3px;color:#9a9a96;font-size:12px}</style>
</head><body>
<h1>MOSAIC</h1>
<p><span class="badge">LIVE CONVEX BACKEND</span> Deterministic simulation experiment ledger</p>
<p>${rows.length} recorded experiments (${completed} completed), served live from Convex.</p>
<p>Frontend: <a href="/">/</a> &middot; Full recorded replay: <a href="${PAGES_ORIGIN}/">opeblow.github.io/mosaic</a> &middot; <a href="/api/ledger">Live JSON API</a></p>
<table><thead><tr><th>Experiment ID</th><th>Scenario</th><th>Seed</th><th>Status</th><th>Native mode</th></tr></thead><tbody>${rowsHtml}</tbody></table>
</body></html>`;
      return new Response(html, {
        status: 200,
        headers: { "Content-Type": "text/html; charset=utf-8", "Cache-Control": "no-store" },
      });
    }

    if (path === "/api/ledger") {
      const rows = await ctx.runQuery(api.experiments.listExperiments, { limit: 100 });
      return new Response(JSON.stringify({ count: rows.length, experiments: rows }, null, 2), {
        status: 200,
        headers: {
          "Content-Type": "application/json; charset=utf-8",
          "Cache-Control": "no-store",
        },
      });
    }

    const asset = SITE_ASSETS[path];
    if (asset) {
      return new Response(asset.body, {
        status: 200,
        headers: { "Content-Type": asset.contentType, "Cache-Control": "no-cache" },
      });
    }

    if (
      path === "/api/summary" ||
      path === "/api/experiments" ||
      path === "/api/replay" ||
      path.startsWith("/data/")
    ) {
      let resource = path;
      if (path === "/api/summary") resource = "/data/summary.json";
      else if (path === "/api/experiments") resource = "/data/experiments.json";
      else if (path === "/api/replay") {
        const index = (await (await fetch(`${PAGES_ORIGIN}/data/replay-index.json`)).json()) as Record<
          string,
          string
        >;
        const file = index[url.searchParams.get("id") ?? ""];
        if (!file) {
          return new Response(JSON.stringify({ detail: "Recorded experiment not found" }), {
            status: 404,
            headers: { "Content-Type": "application/json" },
          });
        }
        resource = `/data/replays/${file}.json`;
      }
      const upstream = await fetch(`${PAGES_ORIGIN}${resource}`);
      return new Response(upstream.body, {
        status: upstream.status,
        headers: {
          "Content-Type": upstream.headers.get("Content-Type") ?? "application/json",
          "Cache-Control": "no-cache",
        },
      });
    }

    return new Response("Not found", { status: 404 });
  }),
});

export default http;
