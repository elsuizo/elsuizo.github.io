import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

// El sitio se sirve desde la raiz de https://elsuizo.github.io/
export default defineConfig({
  plugins: [react()],
  base: '/',
})
