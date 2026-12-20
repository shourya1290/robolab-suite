import React from 'react';
import ReactDOM from 'react-dom/client';
import '@robosim/ui-kit';
import { HiveWorkspace } from './HiveWorkspace';

ReactDOM.createRoot(document.getElementById('root')!).render(
  <React.StrictMode>
    <HiveWorkspace />
  </React.StrictMode>,
);
