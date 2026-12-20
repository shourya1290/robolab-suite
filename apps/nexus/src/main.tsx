import React from 'react';
import ReactDOM from 'react-dom/client';
import '@robosim/ui-kit';
import { NexusWorkspace } from './NexusWorkspace';

ReactDOM.createRoot(document.getElementById('root')!).render(
  <React.StrictMode>
    <NexusWorkspace />
  </React.StrictMode>,
);
