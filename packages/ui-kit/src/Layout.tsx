import React from 'react';
import { ArrowLeft, Radio, Sun, Moon } from 'lucide-react';

export interface SuiteTopBarProps {
  title: string;
  subtitle: string;
  accentColor: string;
  fps?: number;
  rosConnected?: boolean;
  onBackToHub?: () => void;
  hubHref?: string;
  theme?: 'dark' | 'light';
  onToggleTheme?: () => void;
  leftExtra?: React.ReactNode;
  rightExtra?: React.ReactNode;
}

export const SuiteTopBar: React.FC<SuiteTopBarProps> = ({
  title,
  subtitle,
  accentColor,
  fps,
  rosConnected = false,
  onBackToHub,
  hubHref = '../hub/index.html',
  theme = 'dark',
  onToggleTheme,
  leftExtra,
  rightExtra,
}) => {
  return (
    <header className="rs-topbar" data-testid="suite-topbar">
      <div className="rs-topbar-group">
        {onBackToHub ? (
          <button type="button" className="rs-btn sm" onClick={onBackToHub} data-testid="back-hub-btn">
            <ArrowLeft size={13} /> HUB
          </button>
        ) : (
          <a className="rs-btn sm" href={hubHref} style={{ textDecoration: 'none' }} data-testid="back-hub-btn">
            <ArrowLeft size={13} /> HUB
          </a>
        )}
        <div style={{ display: 'flex', alignItems: 'baseline', gap: 8 }}>
          <span style={{ fontWeight: 800, fontSize: 14, letterSpacing: '0.06em', color: accentColor }}>
            {title}
          </span>
          <span style={{ fontSize: 11, color: 'var(--rs-text-muted)' }}>{subtitle}</span>
        </div>
        {leftExtra}
      </div>

      <div className="rs-topbar-group">
        {rightExtra}
        {fps !== undefined && (
          <span className="rs-badge" title="Render Loop Rate">
            {fps} FPS
          </span>
        )}
        <span
          className="rs-badge"
          style={{
            borderColor: rosConnected ? 'var(--rs-emerald)' : 'var(--rs-border)',
            color: rosConnected ? 'var(--rs-emerald)' : 'var(--rs-text-muted)',
          }}
          title="Hermes ROS 2 WebSocket Bridge Status"
        >
          <Radio size={11} /> {rosConnected ? 'ROS 2 BRIDGE' : 'STANDALONE'}
        </span>
        {onToggleTheme && (
          <button type="button" className="rs-btn sm" onClick={onToggleTheme} title="Toggle Theme">
            {theme === 'dark' ? <Sun size={12} /> : <Moon size={12} />}
          </button>
        )}
      </div>
    </header>
  );
};

export const KpiChip: React.FC<{
  label: string;
  value: string | number;
  color?: string;
  testId?: string;
}> = ({ label, value, color = 'var(--rs-text)', testId }) => (
  <div
    data-testid={testId}
    style={{
      background: 'var(--rs-surface)',
      border: '1px solid var(--rs-border)',
      borderRadius: 6,
      padding: '5px 8px',
      display: 'flex',
      flexDirection: 'column',
      gap: 2,
      minWidth: 0,
    }}
  >
    <span style={{ fontSize: 9, fontWeight: 700, textTransform: 'uppercase', letterSpacing: '0.07em', color: 'var(--rs-text-muted)' }}>
      {label}
    </span>
    <span className="rs-mono" style={{ fontSize: 13, fontWeight: 700, color }}>
      {value}
    </span>
  </div>
);
