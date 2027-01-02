import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { createRemoteBridgePlugin } from './scripts/remoteBridgePlugin.mjs';
import { createAngleLimitSlotsPlugin } from './scripts/angleLimitSlotsPlugin.mjs';

export default defineConfig({
  plugins: [react(), createRemoteBridgePlugin(), createAngleLimitSlotsPlugin()],
  server: {
    port: 5173,
    host: true,
  },
});
