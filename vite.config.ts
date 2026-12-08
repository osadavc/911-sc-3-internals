import tailwindcss from '@tailwindcss/vite';
import react from '@vitejs/plugin-react';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';

const page = (file: string) => fileURLToPath(new URL(file, import.meta.url));

export default defineConfig({
  plugins: [react(), tailwindcss()],
  server: { port: 5191, strictPort: true, hmr: { overlay: false } },
  build: { rolldownOptions: { input: { main: page('./index.html'), engine: page('./engine.html') } } },
});
