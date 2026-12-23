import { defineConfig, devices } from '@playwright/test';

const metal = process.platform === 'darwin' && !process.env.SOFTWARE_GL;
const angle = metal ? ['--use-angle=metal', '--enable-gpu'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'];

const local = 'http://127.0.0.1:4175/ur10_example/';
const site = process.env.SITE_URL;

export default defineConfig({
  testDir: 'tests/e2e',
  fullyParallel: true,
  workers: process.env.CI ? 1 : 3,
  timeout: process.env.CI ? 240_000 : 60_000,
  expect: { timeout: process.env.CI ? 60_000 : 10_000 },
  reporter: [['list']],
  use: { baseURL: site ?? local, locale: 'ko-KR', channel: 'chromium', launchOptions: { args: angle } },
  projects: [
    { name: 'desktop', use: { viewport: { width: 1360, height: 820 } }, grepInvert: /@phone/ },
    { name: 'phone', use: { ...devices['iPhone 15'], ...(process.env.CI && { deviceScaleFactor: 1 }), browserName: 'chromium', channel: 'chromium' }, grep: /@phone/ },
  ],
  webServer: site ? undefined : { command: 'node tests/e2e/pages-server.mjs', url: local, reuseExistingServer: !process.env.CI },
});
