// Bundles the browser demo into demo/dist with esbuild.
import { build } from 'esbuild';
import { copyFileSync, mkdirSync } from 'node:fs';

mkdirSync('demo/dist', { recursive: true });
await build({
  entryPoints: ['demo/src/main.ts'],
  bundle: true,
  format: 'esm',
  target: 'es2022',
  sourcemap: true,
  minify: process.argv.includes('--minify'),
  outfile: 'demo/dist/main.js',
  logLevel: 'info',
});
copyFileSync('demo/index.html', 'demo/dist/index.html');
console.log('demo built into demo/dist');
