import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { resolve } from 'node:path';

export default defineConfig({
  base: './',
  plugins: [react()],
  resolve: {
    alias: {
      '@robosim/core-math': resolve(__dirname, 'packages/core-math/src/index.ts'),
      '@robosim/algorithms': resolve(__dirname, 'packages/algorithms/src/index.ts'),
      '@robosim/ui-kit': resolve(__dirname, 'packages/ui-kit/src/index.ts'),
    },
  },
  server: {
    fs: { allow: ['.'] },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    rollupOptions: {
      input: {
        main: resolve(__dirname, 'index.html'),
        hub: resolve(__dirname, 'apps/hub/index.html'),
        slam: resolve(__dirname, 'apps/slam/index.html'),
        nexus: resolve(__dirname, 'apps/nexus/index.html'),
        hive: resolve(__dirname, 'apps/hive/index.html'),
        not_found: resolve(__dirname, '404.html'),
      },
    },
  },
});
