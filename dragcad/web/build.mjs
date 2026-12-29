// node web/build.mjs  - bundles the page into web/dist (needs: npm i three@0.180 esbuild)
import { build } from 'esbuild'; import { copyFileSync } from 'node:fs'; const d = new URL('.', import.meta.url).pathname;
await build({ entryPoints: [d+'src/app.js'], bundle: true, minify: true, format: 'iife', outfile: d+'dist/app.js', legalComments: 'eof', preserveSymlinks: true }); copyFileSync(d+'src/index.html', d+'dist/index.html');
