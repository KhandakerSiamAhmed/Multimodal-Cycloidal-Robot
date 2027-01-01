import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { createRemoteBridgePlugin } from './scripts/remoteBridgePlugin.mjs';

export default defineConfig({
  plugins: [react(), createRemoteBridgePlugin()],
  server: {
    port: 5173,
    host: true,
  },
});
