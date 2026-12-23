import { existsSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import type { Plugin } from 'vite';
import { defineConfig } from 'vitest/config';

const bytes = (path: string) => {
  const file = fileURLToPath(new URL(path, import.meta.url));
  return JSON.stringify(existsSync(file) ? statSync(file).size : 0);
};

const preloadDownloads: Plugin = {
  name: 'preload-downloads',
  transformIndexHtml: {
    order: 'post',
    handler: (_html, { bundle, chunk }) => {
      const used = new Set<string>();
      const visit = (name: string) => {
        const part = bundle?.[name];
        if (part?.type !== 'chunk' || used.has(name)) return;
        used.add(name);
        for (const other of Object.keys(bundle!)) if (/\.(wasm|bin)$/.test(other) && part.code.includes(other.split('/').at(-1)!)) used.add(other);
        part.imports.forEach(visit);
      };
      if (chunk) visit(chunk.fileName);
      return [...used].filter((name) => /\.(wasm|bin)$/.test(name)).map((name) => ({
        tag: 'link', attrs: { rel: 'preload', as: 'fetch', crossorigin: '', href: `./${name}` }, injectTo: 'head' as const,
      }));
    },
  },
};

export default defineConfig({
  base: './',
  plugins: [preloadDownloads],
  define: {
    'import.meta.env.MUJOCO_BYTES': bytes('node_modules/@mujoco/mujoco/mujoco.wasm'),
    'import.meta.env.MODELS_BYTES': bytes('generated/models.bin'),
    'import.meta.env.MOBILE_BYTES': bytes('generated/mobile.bin'),
  },
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
  build: { target: 'es2022', chunkSizeWarningLimit: 1200, rolldownOptions: { input: ['index.html', 'mobile.html'] } },
  test: { include: ['tests/unit/**/*.test.ts'], testTimeout: 120_000 },
});
