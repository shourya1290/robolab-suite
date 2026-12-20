import React from 'react';
import ReactDOM from 'react-dom/client';
import '@robosim/ui-kit';
import { HubWorkspace } from './HubWorkspace';

ReactDOM.createRoot(document.getElementById('root')!).render(
  <React.StrictMode>
    <HubWorkspace />
  </React.StrictMode>,
);
