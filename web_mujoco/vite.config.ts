import { defineConfig } from 'vitest/config';

export default defineConfig({
  base: './',
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
  build: { target: 'es2022', chunkSizeWarningLimit: 1200 },
  test: { include: ['tests/unit/**/*.test.ts'], testTimeout: 30_000 },
});
