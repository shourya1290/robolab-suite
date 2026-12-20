import React from 'react';
import ReactDOM from 'react-dom/client';
import '@robosim/ui-kit';
import { SlamWorkspace } from './SlamWorkspace';

ReactDOM.createRoot(document.getElementById('root')!).render(
  <React.StrictMode>
    <SlamWorkspace />
  </React.StrictMode>,
);
