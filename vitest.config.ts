import { defineConfig } from 'vitest/config';
import { resolve } from 'node:path';

export default defineConfig({
  resolve: {
    alias: {
      '@robosim/core-math': resolve(__dirname, 'packages/core-math/src/index.ts'),
      '@robosim/algorithms': resolve(__dirname, 'packages/algorithms/src/index.ts'),
      '@robosim/ui-kit': resolve(__dirname, 'packages/ui-kit/src/index.ts'),
    },
  },
  test: {
    include: ['packages/**/tests/**/*.test.ts'],
    environment: 'node',
  },
});
