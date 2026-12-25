import { useCallback, useEffect, useRef, useState } from 'react';
import type {
  AckInfo,
  CommandAck,
  LinkStatus,
  ServerError,
  SimCommand,
  SimState,
} from '../types';

interface SocketBox {
  scenarioId: string;
  state: SimState | null;
  stateCount: number;
  status: LinkStatus;
  attempt: number;
  rate: number;
  lastAck: AckInfo | null;
  socketError: string | null;
  serverError: string | null;
  lastMessageAt: number;
}

const EMPTY_BOX: SocketBox = {
  scenarioId: '',
  state: null,
  stateCount: 0,
  status: 'connecting',
  attempt: 0,
  rate: 0,
  lastAck: null,
  socketError: null,
  serverError: null,
  lastMessageAt: 0,
};

const RETRY_BASE_MS = 600;
const RETRY_MAX_MS = 6000;

export interface SimSocketResult {
  state: SimState | null;
  stateCount: number;
  status: LinkStatus;
  attempt: number;
  rate: number;
  lastAck: AckInfo | null;
  socketError: string | null;
  serverError: string | null;
  stateRef: React.RefObject<SimState | null>;
  send: (command: SimCommand) => boolean;
  clearServerError: () => void;
}

/**
 * Authoritative physics link.
 *
 * - One socket per scenario; switching scenarios closes the previous socket first.
 * - Automatic reconnect with exponential backoff (600ms → 6s, capped) and jitter.
 * - Never mutates or synthesises physics: every pose arrives through `state`.
 * - `stateRef` always points at the newest message so the Three.js frame loop can
 *   consume it without waiting for a React render.
 */
export function useSimSocket(scenarioId: string): SimSocketResult {
  const [box, setBox] = useState<SocketBox>(EMPTY_BOX);
  const stateRef = useRef<SimState | null>(null);
  const wsRef = useRef<WebSocket | null>(null);
  const wsScenarioRef = useRef<string>('');
  const scenarioRef = useRef<string>(scenarioId);
  scenarioRef.current = scenarioId;

  useEffect(() => {
    if (!scenarioId) return;

    let disposed = false;
    let ws: WebSocket | null = null;
    let retryTimer: number | null = null;
    let failures = 0;
    const timestamps: number[] = [];

    stateRef.current = null;
    wsScenarioRef.current = '';

    setBox({
      scenarioId,
      state: null,
      stateCount: 0,
      status: 'connecting',
      attempt: 0,
      rate: 0,
      lastAck: null,
      socketError: null,
      serverError: null,
      lastMessageAt: 0,
    });

    const scheduleRetry = () => {
      if (disposed) return;
      failures += 1;
      const backoff = Math.min(RETRY_BASE_MS * 2 ** (failures - 1), RETRY_MAX_MS);
      const delay = backoff + Math.floor(Math.random() * 180);
      setBox((prev) =>
        prev.scenarioId === scenarioId
          ? { ...prev, status: 'reconnecting', attempt: failures, rate: 0 }
          : prev,
      );
      retryTimer = window.setTimeout(() => {
        retryTimer = null;
        connect();
      }, delay);
    };

    const connect = () => {
      if (disposed) return;
      const protocol = window.location.protocol === 'https:' ? 'wss' : 'ws';
      const url = `${protocol}://${window.location.host}/ws/sim/${encodeURIComponent(scenarioId)}`;
      let socket: WebSocket;
      try {
        socket = new WebSocket(url);
      } catch (error) {
        setBox((prev) =>
          prev.scenarioId === scenarioId
            ? {
                ...prev,
                socketError: error instanceof Error ? error.message : 'Unable to open WebSocket',
              }
            : prev,
        );
        scheduleRetry();
        return;
      }

      ws = socket;
      wsRef.current = socket;
      wsScenarioRef.current = scenarioId;

      socket.onopen = () => {
        if (disposed || ws !== socket) return;
        failures = 0;
        setBox((prev) =>
          prev.scenarioId === scenarioId
            ? { ...prev, status: 'live', attempt: 0, socketError: null, rate: 0 }
            : prev,
        );
      };

      socket.onmessage = (event: MessageEvent) => {
        if (disposed || ws !== socket) return;
        let payload: unknown;
        try {
          payload = JSON.parse(String(event.data));
        } catch {
          return;
        }
        if (!payload || typeof payload !== 'object') return;
        const message = payload as { type?: string; [key: string]: unknown };

        if (message.type === 'state') {
          const incoming = payload as SimState;
          if (incoming.scenario && incoming.scenario !== scenarioId) return;
          const now = performance.now();
          timestamps.push(now);
          while (timestamps.length > 0 && now - timestamps[0] > 1000) timestamps.shift();
          stateRef.current = incoming;
          setBox((prev) => {
            const base = prev.scenarioId === scenarioId ? prev : { ...EMPTY_BOX, scenarioId };
            return {
              ...base,
              state: incoming,
              stateCount: base.stateCount + 1,
              rate: timestamps.length,
              status: 'live',
              attempt: 0,
              lastMessageAt: now,
              socketError: null,
            };
          });
        } else if (message.type === 'ack') {
          const ack = payload as CommandAck;
          const info: AckInfo = {
            action: ack.action ?? 'command',
            ok: ack.ok !== false,
            at: Date.now(),
          };
          setBox((prev) =>
            prev.scenarioId === scenarioId
              ? { ...prev, lastAck: info, serverError: info.ok ? null : prev.serverError }
              : prev,
          );
        } else if (message.type === 'error') {
          const messageText = (payload as ServerError).message ?? 'Command rejected by server';
          setBox((prev) =>
            prev.scenarioId === scenarioId ? { ...prev, serverError: messageText } : prev,
          );
        }
      };

      socket.onerror = () => {
        // The close event that follows owns reconnection. Nothing synthetic is emitted here.
      };

      socket.onclose = (event: CloseEvent) => {
        if (disposed || ws !== socket) return;
        if (wsRef.current === socket) {
          wsRef.current = null;
          wsScenarioRef.current = '';
        }
        const reason =
          event.code === 1000
            ? 'Live link closed by server'
            : `Live link lost (${event.code || 'network error'})`;
        setBox((prev) =>
          prev.scenarioId === scenarioId
            ? { ...prev, socketError: reason, rate: 0, status: 'reconnecting' }
            : prev,
        );
        scheduleRetry();
      };
    };

    connect();

    return () => {
      disposed = true;
      if (retryTimer !== null) window.clearTimeout(retryTimer);
      if (ws) {
        ws.onopen = null;
        ws.onmessage = null;
        ws.onerror = null;
        ws.onclose = null;
        try {
          ws.close(1000, 'scenario switch');
        } catch {
          /* already closed */
        }
        if (wsRef.current === ws) {
          wsRef.current = null;
          wsScenarioRef.current = '';
        }
      }
      stateRef.current = null;
    };
  }, [scenarioId]);

  const send = useCallback((command: SimCommand): boolean => {
    const socket = wsRef.current;
    if (
      !socket ||
      socket.readyState !== WebSocket.OPEN ||
      wsScenarioRef.current !== scenarioRef.current
    ) {
      return false;
    }
    try {
      socket.send(JSON.stringify(command));
      return true;
    } catch {
      return false;
    }
  }, []);

  const clearServerError = useCallback(() => {
    setBox((prev) => (prev.serverError ? { ...prev, serverError: null } : prev));
  }, []);

  const current = box.scenarioId === scenarioId ? box : EMPTY_BOX;

  return {
    state: current.state,
    stateCount: current.stateCount,
    status: current.status,
    attempt: current.attempt,
    rate: current.rate,
    lastAck: current.lastAck,
    socketError: current.socketError,
    serverError: current.serverError,
    stateRef,
    send,
    clearServerError,
  };
}
