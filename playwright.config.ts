import { defineConfig } from '@playwright/test';

export default defineConfig({
  testDir: './tests/e2e',
  timeout: 35000,
  use: {
    baseURL: 'http://127.0.0.1:4173',
    headless: true,
    launchOptions: {
      args: [
        '--use-gl=angle',
        '--use-angle=swiftshader',
        '--enable-webgl',
        '--ignore-gpu-blocklist',
      ],
    },
  },
  webServer: {
    command: 'npx vite --config vite.suite.config.ts --port 4173 --strictPort --host 127.0.0.1',
    url: 'http://127.0.0.1:4173/apps/hub/index.html',
    reuseExistingServer: !process.env.CI,
    timeout: 20000,
  },
});
