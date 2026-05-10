# Agent Notes

## UI Screenshots

Use `scripts/screenshot-desktop` whenever you need to verify whether a GUI app
or desktop UI is actually visible and rendering correctly.

```bash
./scripts/screenshot-desktop
```

The script prints the absolute path to a PNG, normally under `.screenshots/`.
Pass that printed path to the `view_image` tool and inspect the pixels directly.
Do this in addition to checking processes or window metadata, because a process
can be alive while the UI is blank, hidden, or not drawing.

Example workflow:

1. Start or interact with the UI app.
2. Run `./scripts/screenshot-desktop`.
3. Open the printed PNG path with `view_image`.
4. Judge whether the expected window/content is visibly present and correctly rendered.
