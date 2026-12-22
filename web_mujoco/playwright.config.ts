import { defineConfig, devices } from '@playwright/test';

const angle = process.platform === 'darwin' ? ['--use-angle=metal', '--enable-gpu'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'];

export default defineConfig({
  testDir: 'tests/e2e',
  fullyParallel: true,
  workers: process.env.CI ? 1 : 3,
  timeout: process.env.CI ? 240_000 : 60_000,
  expect: { timeout: process.env.CI ? 60_000 : 10_000 },
  reporter: [['list']],
  use: { baseURL: 'http://127.0.0.1:4175/ur10_example/', channel: 'chromium', launchOptions: { args: angle } },
  projects: [
    { name: 'desktop', use: { viewport: { width: 1360, height: 820 } }, grepInvert: /@phone/ },
    { name: 'phone', use: { ...devices['Pixel 7'], channel: 'chromium' }, grep: /@phone/ },
  ],
  webServer: { command: 'node tests/e2e/pages-server.mjs', url: 'http://127.0.0.1:4175/ur10_example/', reuseExistingServer: !process.env.CI },
});
