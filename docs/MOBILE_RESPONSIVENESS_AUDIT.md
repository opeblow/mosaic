# Mobile Responsiveness Audit

## Test method

Ran the local application in Chromium with Playwright. Each viewport loaded the landing page, replay page, and experiment page from the local Python server. Checks covered HTTP status, JavaScript page errors, document width, canvas bounds, mobile menu opening, replay playback, and touch-control sizes.

| Viewport | Landing | Replay | Experiments | Horizontal overflow |
| --- | --- | --- | --- | --- |
| 360 × 800 | Pass | Pass | Pass | None |
| 375 × 812 | Pass | Pass | Pass | None |
| 390 × 844 | Pass | Pass | Pass | None |
| 430 × 932 | Pass | Pass | Pass | None |
| 768 × 1024 | Pass | Pass | Pass | None |
| 1024 × 768 | Pass | Pass | Pass | None |
| 1440 × 900 | Pass | Pass | Pass | None |
| 1920 × 1080 | Pass | Pass | Pass | None |

## Findings and corrections

- The landing replay loop updated a removed `#hero-safety` element and threw a browser error. Removed the stale update. The animation now displays recorded speed, track count, and timestamp without throwing. The hero loop stays still when reduced motion is requested.
- The mobile check also exposed inherited pale accordion detail text on the light landing surface. The detail copy now uses a readable blue with no dark shadow.
- At narrow widths, the header links had small hit areas and no menu control. Added a native disclosure menu through 1000 px, with 44 px menu targets and an explicit active-page state.
- The experiment comparison cards expanded to their nested table's minimum width. Constrained cards to the available column and let their table content scroll inside the card. Document width now matches the tested viewport.
- Replay play/reset, speed, timeline, overlay, and object-selection controls now have touch-sized targets at phone and tablet widths. The canvas scales with the available column and remains interactive.
- The replay had been redrawing and rebuilding telemetry DOM while paused. It now draws the selected frame once and schedules animation frames only during active playback; reset, timeline, overlay, and inspection actions update the frame directly.
- The replay telemetry remains stacked beneath the scene on phones. The desktop two-column inspection layout remains in place at larger widths.

## Interaction checks

- Opened the mobile menu at 360, 375, 390, and 430 px; all four navigation links were visible.
- Started recorded playback at 390 px; the control changed to Pause.
- Selected a tracked object at 390 px using its 44 px touch target; the inspector selected the object. Playback advanced the timeline after Play.
- With reduced motion enabled, the landing replay remained on its initial recorded frame.
- Loaded real recorded local artifacts for all routes. The API health endpoint returned `ready`; the replay rendered the saved vehicle and tracked object data.
- No page errors or horizontal document overflow occurred in the tested viewport matrix.

## Evidence

Local Chromium screenshots are in the ignored `outputs/mobile-audit/` directory: `home-390.png`, `home-1440.png`, `simulator-390.png`, and `simulator-1440.png`. These are local test evidence and are not part of a public deployment.

This audit covers the local application and local recorded data. It does not claim mobile verification of a production deployment.
