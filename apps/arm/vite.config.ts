import { defineConfig } from 'vite';

export default defineConfig({
  server: {
    port: 5174,
    strictPort: true,
    fs: {
      allow: ['../..'],
    },
  },
  build: {
    target: 'es2022',
  },
});
