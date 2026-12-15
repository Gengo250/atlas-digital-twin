import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';
// Pages: the ATLAS twin (index.html, LIVE ROS / DEMO), the operations console (ops.html) and the camera render
// worker (camera.html, used by the perception service: vision/README.md).
const page = (name: string) => fileURLToPath(new URL(name, import.meta.url));
export default defineConfig({
  server: { host: '127.0.0.1', port: 5173, strictPort: true },
  build: { rollupOptions: { input: { main: page('index.html'), camera: page('camera.html'), ops: page('ops.html') } } },
});
