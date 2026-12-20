import { test, expect } from '@playwright/test';

test('Hermes RoboSim Hub loads with zero login and passes multi-viewport overflow guards', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (err) => errors.push(err.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') errors.push(msg.text());
  });

  await page.goto('/apps/hub/index.html');
  await expect(page.getByText('Select a Robotics Engine to Launch')).toBeVisible();
  await expect(page.getByText('NO LOGIN REQUIRED')).toBeVisible();

  for (const width of [320, 375, 768, 1024, 1440]) {
    await page.setViewportSize({ width, height: 800 });
    const overflow = await page.evaluate(() => document.documentElement.scrollWidth - document.documentElement.clientWidth);
    expect(overflow).toBeLessThanOrEqual(0);
    await expect(page.getByTestId('launch-slam')).toBeVisible();
  }

  expect(errors).toHaveLength(0);
});

test('Atlas SLAM simulation launches cleanly, explores map, and computes EKF telemetry without console errors', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (err) => errors.push(err.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') errors.push(msg.text());
  });

  await page.goto('/apps/slam/index.html');
  await expect(page.getByTestId('slam-status-text')).toHaveText('Stopped');

  await page.locator('#chkFrontier').check();
  await page.getByTestId('slam-launch-btn').click();
  await expect(page.getByTestId('slam-status-text')).toHaveText('Running');

  await page.waitForTimeout(1400);
  const ekfText = await page.getByTestId('stat-ekf').textContent();
  expect(ekfText).toContain('±');
  expect(ekfText).toContain('m');

  const distText = await page.getByTestId('stat-distance').textContent();
  expect(distText).toContain('m');
  expect(errors).toHaveLength(0);
});

test('Nexus 6-DOF solves DLS IK, switches DOFs, and opens Curriculum without errors', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (err) => errors.push(err.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') errors.push(msg.text());
  });

  await page.goto('/apps/nexus/index.html');
  await page.getByTestId('nexus-solve-ik').click();
  await expect(page.getByText(/Solution Found/)).toBeVisible();

  await page.getByText(/CURRICULUM/).click();
  await expect(page.getByText('01 · Forward & IK Precision Reach')).toBeVisible();
  await page.getByRole('button', { name: 'CLOSE' }).click();

  await page.getByText('DYN', { exact: true }).click();
  await page.getByTestId('dof-btn-3').click();
  await expect(page.getByText('Degrees of Freedom (3-DOF)')).toBeVisible();
  await page.getByTestId('dof-btn-6').click();
  await expect(page.getByText('Degrees of Freedom (6-DOF)')).toBeVisible();

  expect(errors).toHaveLength(0);
});

test('FleetHive 3D queues urgent tasks and runs 4-strategy sweep cleanly', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (err) => errors.push(err.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') errors.push(msg.text());
  });

  await page.goto('/apps/hive/index.html');
  await page.getByTestId('hive-urgent-btn').click();
  await page.getByRole('button', { name: 'COMPARE' }).first().click();
  await page.getByTestId('hive-run-benchmark').click();
  await expect(page.getByRole('cell', { name: 'AUCTION' })).toBeVisible();

  expect(errors).toHaveLength(0);
});
