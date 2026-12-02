# ModSim website

One Docusaurus application serves the project homepage and the Diátaxis manual.
Authored documentation lives in [docs/](../docs/index.md); the homepage lives in
[src/pages/index.tsx](src/pages/index.tsx).

From the repository root, after installing the documented Python and Graphviz dependencies:

```bash
npm --prefix website ci
npm --prefix website run docs:dev
```

Open <http://localhost:3000/ModSim/>.

- [Local development](../docs/contribute/local-development.md)
- [API and UML generation](../docs/contribute/documentation-generation.md)
- [Theme implementation](../docs/contribute/website-theme.md)
- [Assets and provenance](../docs/contribute/site-assets.md)
- [Build and GitHub Pages](../docs/contribute/github-pages.md)

Keep generated API pages, diagrams, dependencies, build output, and local reports
out of Git. The contribution guides contain the development and review workflow.
