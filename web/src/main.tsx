import { createRoot } from 'react-dom/client';
import '@fontsource-variable/space-grotesk';
import '@fontsource-variable/jetbrains-mono';
import '@fontsource/instrument-serif/latin-400.css';
import '@fontsource/instrument-serif/latin-400-italic.css';
import './styles/app.css';
import App from './App';

const container = document.getElementById('root');
if (!container) {
  throw new Error('ER-Sim Lab: #root mount point was not found');
}

createRoot(container).render(<App />);
