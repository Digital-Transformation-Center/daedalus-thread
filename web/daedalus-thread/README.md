# Daedalus Thread Documentation Site

Astro + Starlight documentation and progress site for the [Daedalus Thread](https://github.com/Digital-Transformation-Center/daedalus-thread) project.

## Local Development

Run commands from `web/daedalus-thread/`:

```powershell
npm ci
npm run dev
```

The dev server serves the site at `http://localhost:4321/daedalus-thread/`.

## Build and Preview

```powershell
npm run build
npm run preview
```

Production builds deploy automatically to GitHub Pages via `.github/workflows/deploy.yml` on pushes to `main`.

## Structure

- `src/content/docs/` - Documentation pages and chronological project updates (`updates/entries/`)
- `src/components/` - Interactive Astro components (3D `CadViewer`, `Hero`, `UpdateFeed`, `PhaseRail`, `SideBySide`)
- `public/models/` - Static STL meshes loaded by the interactive 3D CAD viewer
