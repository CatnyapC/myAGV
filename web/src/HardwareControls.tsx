import { useTranslation } from './language';
import { useId, useLayoutEffect, useRef, useState, type PointerEvent } from 'react';
import { createPortal } from 'react-dom';
import { ShieldCheck } from 'lucide-react';
import { Button } from './ui';
import type { Origin, Stations } from './mapGeometry';

import { type HardwareState } from './api';
export type { HardwareState } from './api';
export type HeldInput = { mode: string; key: string } | null;

type Props = { stations: Stations; state?: HardwareState; connected: boolean; goal: Origin | null;
  command: (type: string, values?: Record<string, unknown>) => Promise<void>;
  hold: (input: HeldInput) => void; stop: () => void };

export function StopRecovery({ state, connected, command }: Pick<Props, 'state' | 'connected' | 'command'>) {
  const t = useTranslation();
  const [pending, setPending] = useState(false);
  const [tooltip, setTooltip] = useState<{ top: number; left: number } | null>(null);
  const trigger = useRef<HTMLSpanElement>(null);
  const popup = useRef<HTMLDivElement>(null);
  const tooltipId = useId();
  const visible = state?.phase === 'fault' || state?.phase === 'recovering_stop';
  const open = tooltip !== null;
  useLayoutEffect(() => {
    if (!visible) { setTooltip(null); return; }
    if (!open) return;
    const place = () => {
      if (!trigger.current || !popup.current) return;
      const rect = trigger.current.getBoundingClientRect();
      const height = popup.current.getBoundingClientRect().height;
      const top = rect.bottom + height > window.innerHeight - 8 ? Math.max(8, rect.top - height) : rect.bottom;
      const left = Math.max(8, Math.min(rect.right - 280, window.innerWidth - 288));
      setTooltip(value => value && (value.top !== top || value.left !== left) ? { top, left } : value);
    };
    place();
    const hide = () => setTooltip(null);
    const escape = (event: KeyboardEvent) => { if (event.key === 'Escape') hide(); };
    window.addEventListener('resize', place); window.addEventListener('scroll', place, true);
    document.addEventListener('keydown', escape);
    return () => {
      window.removeEventListener('resize', place); window.removeEventListener('scroll', place, true);
      document.removeEventListener('keydown', escape);
    };
  }, [open, visible, pending, state?.phase, state?.status, state?.arm_error]);
  if (!visible || !state) return null;
  const showTooltip = () => {
    const rect = trigger.current!.getBoundingClientRect();
    setTooltip({ top: rect.bottom, left: Math.max(8, Math.min(rect.right - 280, window.innerWidth - 288)) });
  };
  const leaveTooltip = (event: PointerEvent<HTMLElement>) => {
    const target = event.relatedTarget instanceof Node ? event.relatedTarget : null;
    if (trigger.current?.matches(':focus-within') || trigger.current?.contains(target) || popup.current?.contains(target)) return;
    setTooltip(null);
  };
  const checking = pending || state.phase === 'recovering_stop';
  const description = `${t('Verify base, wheels and arm are stopped. Click to clear fault. Fresh feedback required; homing resets. Previous task stays stopped.')}\n${state.status}${state.arm_error ? ` · ${state.arm_error}` : ''}`;
  return <>
    <span className="sr-only" role="alert">{t("Stop unconfirmed · motion locked")}</span>
    <span ref={trigger} className="stop-recovery-trigger" tabIndex={!connected || checking ? 0 : undefined}
      aria-describedby={open ? tooltipId : undefined} onPointerEnter={showTooltip} onPointerLeave={leaveTooltip}
      onFocus={showTooltip} onBlur={() => setTooltip(null)}>
    <Button variant="ghost" className="icon stop-recovery" aria-label={checking ? t("Validating stop") : t("Validate stop and clear fault")}
      aria-describedby={open ? tooltipId : undefined} aria-busy={checking}
      disabled={!connected || checking} onClick={async () => {
        setPending(true);
        try { await command('recover_stop', { confirmed: true }); }
        finally { setPending(false); }
      }}><ShieldCheck size={16} /></Button></span>
    {tooltip && createPortal(<div ref={popup} className="dark stop-recovery-tooltip" style={tooltip} onPointerLeave={leaveTooltip}>
      <div id={tooltipId} role="tooltip">{checking ? t("Validating stopped hardware…") : description}</div>
    </div>, document.body)}
  </>;
}

export function HardwareControls({ stations, state, connected, goal, command, hold, stop, skipBaseAlign, onSkipBaseAlign }: Props & { skipBaseAlign: boolean; onSkipBaseAlign: (value: boolean) => void }) {
  const t = useTranslation();
  const [mode, setMode] = useState('BASE');
  const [name, setName] = useState('');
  const [radius, setRadius] = useState(String(state?.clearance_m ?? .21));
  const [measured, setMeasured] = useState(false);
  const [confirmation, setConfirmation] = useState<{ type: string; message: string; values?: Record<string, unknown> } | null>(null);
  const [confirming, setConfirming] = useState(false);
  const idle = connected && state?.phase === 'idle';
  const review = state?.phase === 'review_grasp';
  const holding = state?.phase === 'verify_grasp';
  const move = (event: PointerEvent<HTMLButtonElement>, key: string) => {
    event.preventDefault(); event.currentTarget.setPointerCapture(event.pointerId);
    const input = { mode, key }; hold(input);
    void command('manual', { mode, input });
  };
  const release = () => { hold(null); stop(); };
  const button = (key: string, label: string) => <Button key={key} disabled={!connected || !state?.motion_available || (!idle && state.phase !== 'manual' && !(state.phase === 'working' && state.status === 'manual')) || (mode === 'ARM' && !state.arm_homed)}
    style={{ touchAction: 'none' }} onPointerDown={e => move(e, key)} onPointerUp={release}
    onPointerCancel={release} onLostPointerCapture={() => hold(null)}
    onKeyDown={e => { if (e.key === ' ' || e.key === 'Enter') { e.preventDefault(); if (!e.repeat) { const input = { mode, key }; hold(input); void command('manual', { mode, input }); } } }}
    onKeyUp={e => { if (e.key === ' ' || e.key === 'Enter') { e.preventDefault(); release(); } }} onBlur={() => hold(null)} aria-label={`${t('Hold')} ${label}`}>{label}</Button>;
  return <details className="hardware-controls" open>
    <summary>{t("Hardware controls")}</summary>
    <label><input type="checkbox" checked={skipBaseAlign} disabled={!idle} onChange={e => onSkipBaseAlign(e.target.checked)} /> {t("Skip base align")}</label>
    <span className="muted">{t("Fetch and alignment tests go straight to arm alignment. Approach still runs during Fetch.")}</span>
    {state?.phase === 'teleop' && <div role="status"><strong>{t("TELEOP controls hardware")}</strong><p>{t("Item Z and GOAL recording remain available. Exit TELEOP to resume WebUI motion; stopped feedback is verified automatically.")}</p></div>}
    {confirmation && <div role="alertdialog" aria-label={t("Confirm hardware action")}>
      <p>{confirmation.message}</p>
      <Button disabled={confirming || !connected || !idle} onClick={async () => {
        setConfirming(true);
        try { await command(confirmation.type, confirmation.values); }
        finally { setConfirming(false); setConfirmation(null); }
      }}>{confirming ? t("Checking…") : t("Confirm")}</Button>
      <Button disabled={confirming} onClick={() => setConfirmation(null)}>{t("Cancel")}</Button>
    </div>}
    <span className="muted">{state ? `${t('Driver')} ${state.driver_watchdog ? '✓' : '✗'} · ${t('Sensors')} ${state.sensors_ready ? '✓' : '✗'} · ${t('Exclusive')} ${state.exclusive ? '✓' : '✗'} · ${t('Pose confirmed')} ${state.localized ? '✓' : '✗'} · ${t('Zones')} ${state.zones_ready ? '✓' : '✗'}` : t("Controller unavailable")}</span>
    {!state?.mapping_mode && <div className="action-line">
      <Button disabled={!idle || !goal || state?.mapping_mode} onClick={() => void command('initial_pose', { goal })}>{t("Set pose from goal")}</Button>
      <Button disabled={!idle} onClick={() => void command('confirm_localization')}>{t("Confirm map pose")}</Button>
    </div>}
    <span className="muted">{state?.mapping_mode ? t("Live SLAM establishes the map pose automatically from fresh LiDAR and odometry.") : t("Pose confirmation is a manual check: the map marker must match the real robot position and heading. Confirmations reset when the controller restarts.")}</span>
    <div className="action-line">
      <Button disabled={!idle || !state?.arm_available || !state.arm_homed || !state.transport_angles} onClick={() => void command('transport')}>{t("Transport pose")}</Button>
      <Button disabled={!idle || !state?.arm_available} onClick={() => setConfirmation({ type: 'home', message: t("Home the real arm now? Clear its full travel area.") })}>{t("Home arm")}</Button>
      <Button disabled={!idle || !state?.arm_available || state.arm_homed} onClick={() => setConfirmation({ type: 'confirm_homed', message: t("Confirm the arm has already completed homing since power-on?") })}>{state?.arm_homed ? t("Arm homed ✓") : t("Already homed")}</Button>
    </div>
    <span className="muted">P340 {state?.arm_angles?.map(v => `${v.toFixed(1)}°`).join(' / ') || state?.arm_error || t("Feedback unavailable")}</span>
    <label className="setting-row">{t("Manual mode")}<select value={mode} disabled={!idle} onChange={e => { hold(null); setMode(e.target.value); }}>
      {['BASE', 'ARM', 'PICKUP'].map(v => <option key={v} value={v}>{t(v)}</option>)}
    </select></label>
    <span className="muted">{t("Hold with pointer to move. Release to stop. Manual base driving bypasses no-go planning; watch the robot.")}</span>
    <div className="action-line">{mode !== 'ARM' && [['forward',t("Forward")],['back',t("Back")],['ccw','↶'],['cw','↷'], ...(mode === 'BASE' ? [['left',t("Left")],['right',t("Right")]] : [])].map(([key,label]) => button(key,label))}</div>
    <div className="action-line">{mode !== 'BASE' && ['X+','X-','Y+','Y-','Z+','Z-'].map(key => button(key,key))}</div>
    {mode === 'PICKUP' && <span className="muted">{t("Face forward at J1=90°: X forward/back, Y left/right, Z up/down.")}</span>}
    <div className="action-line">
      <Button disabled={!idle || !state?.arm_homed} onClick={() => void command('gripper', { value: 100 })}>{t("Open gripper")}</Button>
      <Button disabled={!idle || !state?.arm_homed} onClick={() => void command('gripper', { value: 0 })}>{t("Close gripper")}</Button>
    </div>
    <label className="setting-row">{t("Folded clearance radius (m)")}<input type="number" min=".15" max="1" step=".01" value={radius} disabled={!idle} onChange={e => { setRadius(e.target.value); setMeasured(false); }} /></label>
    <label><input type="checkbox" checked={measured} disabled={!idle} onChange={e => setMeasured(e.target.checked)} /> {t("Arm folded; measured radius encloses base, arm and payload")}</label>
    <Button disabled={!idle || !state?.arm_homed || !measured} onClick={() => void command('transport_record', { clearance_m: Number(radius), measured })}>{t("Record transport pose")}</Button>
    <label className="setting-row">{t("Station name")}<input value={name} maxLength={100} disabled={!idle} onChange={e => setName(e.target.value)} /></label>
    <Button disabled={!idle || !state?.arm_homed || !state?.localized || !name.trim()} onClick={() => {
      const previous = stations[name.trim()];
      const values = { name: name.trim(), overwrite: Boolean(previous), expected_station: previous };
      if (previous) setConfirmation({ type: 'teach', values, message: t("Overwrite this station with the current base and arm pose? Linked items will need reconfirmation.") });
      else void command('teach', values);
    }}>{t("Teach current base + arm pose")}</Button>
    {(review || holding) && <div role="alert">
      <strong>{review ? t("Inspect live arm camera; align before grasp") : t("Inspect live arm camera; verify object held")}</strong>
      {review && <div className="action-line">{['X+', 'X-', 'Y+', 'Y-', 'Z+', 'Z-'].map(key => <Button key={key} onClick={() => void command('align_step', { axis: key[0], direction: key[1] === '+' ? 1 : -1 })}>{key} 1 mm</Button>)}</div>}
      <Button disabled={!connected} onClick={() => void command('confirm', { stage: state?.phase, task_id: state?.task_id })}>{review ? t("Confirm grasp alignment") : t("Confirm possession and return")}</Button>
      <Button variant="danger" onClick={stop}>{t("Abort / STOP")}</Button>
    </div>}
  </details>;
}
