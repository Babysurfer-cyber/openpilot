import { createEffect, createSignal } from 'solid-js';
import {
  apiJson, createMemory, HttpError, supportsFeature, type Capabilities, type ModelChoice, type ModelSnapshot, type paths,
} from '@carrot/protocol';

const models = '/api/v1/system/models' satisfies keyof paths;
export type Change = { choice: ModelChoice; expected: string };
type Failure = 'conflict' | 'forbidden' | 'failed';

function validate(data: ModelSnapshot) {
  const text = (value: unknown) => typeof value === 'string';
  const choices = data?.choices;
  if (!data || !Array.isArray(choices) || !choices.length || new Set(choices.map(item => item?.id)).size !== choices.length
    || !choices.every(item => item && text(item.id) && item.id && text(item.name) && item.name
      && typeof item.noo === 'boolean' && typeof item.downloaded === 'boolean')
    || ![data.effective_name, data.selected, data.pending_name].every(value => text(value) && value)
    || ![data.downloading, data.downloading_name, data.acknowledgment].every(text)
    || typeof data.failed !== 'boolean' || typeof data.sunnypilot_missing !== 'boolean')
    throw new Error('Invalid model snapshot');
  return data;
}

// Every answer runs the device's own Python. A cold start takes seconds.
const timeoutMs = 25_000;

async function submit({ choice, expected }: Change): Promise<ModelSnapshot | Failure> {
  try {
    const data = validate(await apiJson('patch', models, { body: { id: choice.id, expected }, timeoutMs }));
    return data.selected === choice.id ? data : 'conflict';
  } catch (error) {
    if (error instanceof HttpError && error.status === 409) return 'conflict';
    if (error instanceof HttpError && error.status === 403) return 'forbidden';
    return 'failed';
  }
}

const delay = (data: ModelSnapshot | undefined) => data?.downloading ? 10_000 : 60_000;

// Returning to this page must wait for an outstanding write.
let pending: ReturnType<typeof submit> | undefined;
const memory = createMemory<ModelSnapshot>();

export function createModelSource(features: () => Capabilities | undefined, active: () => boolean) {
  const [snapshot, setSnapshot] = createSignal<ModelSnapshot>();
  const [status, setStatus] = createSignal<'loading' | 'ready' | 'error' | 'unsupported'>('loading');
  const [result, setResult] = createSignal<'saved' | Failure>();
  const [busy, setBusy] = createSignal(false);
  const [preview, setPreview] = createSignal<Change>();
  const canSelect = () => supportsFeature(features(), 'select_model');
  let read: AbortController | undefined;
  let visit: AbortController | undefined;
  let timer: number | undefined;

  function pause() {
    window.clearTimeout(timer);
    read?.abort();
    read = undefined;
  }

  function schedule() {
    if (active() && !document.hidden) timer = window.setTimeout(refresh, delay(snapshot()));
  }

  function publish(data: ModelSnapshot) {
    // Polling must not replace rows that did not change.
    setSnapshot(old => JSON.stringify(old) === JSON.stringify(data) ? old : data);
    setStatus('ready');
    schedule();
  }

  function refresh() {
    if (preview() || busy()) return;
    void load();
  }

  async function load() {
    pause();
    if (document.hidden || !supportsFeature(features(), 'get_models')) return;
    const request = read = new AbortController();
    const signal = request.signal;
    try {
      if (pending) await pending;
      signal.throwIfAborted();
      const mark = memory.mark();
      const data = validate(await apiJson('get', models, { signal, timeoutMs }));
      signal.throwIfAborted();
      publish(memory.keep(data, mark));
    } catch {
      if (!signal.aborted) {
        setSnapshot(undefined);
        setStatus('error');
      }
    }
  }

  createEffect(() => ({ caps: features(), active: active() }), ({ caps, active }) => {
    if (!active) return;
    setResult(undefined);
    setPreview(undefined);
    setBusy(false);
    const kept = caps && memory.recall();
    setSnapshot(kept);
    setStatus(kept ? 'ready' : 'loading');
    if (!caps) return;
    if (!supportsFeature(caps, 'get_models')) {
      setStatus('unsupported');
      return;
    }
    const controller = visit = new AbortController();
    void load();
    document.addEventListener('visibilitychange', refresh);
    window.addEventListener('online', refresh);
    return () => {
      controller.abort();
      pause();
      document.removeEventListener('visibilitychange', refresh);
      window.removeEventListener('online', refresh);
    };
  });

  async function confirm() {
    const change = preview();
    const signal = visit?.signal;
    if (busy() || pending || !change || !signal || signal.aborted) return;
    if (!canSelect() || snapshot()?.selected !== change.expected) return;
    setPreview(undefined);
    setBusy(true);
    setResult(undefined);
    pending = submit(change);
    const receipt = await pending;
    pending = undefined;
    if (signal.aborted) return;
    setBusy(false);
    if (typeof receipt === 'string') {
      setResult(receipt);
      setSnapshot(undefined);
      setStatus('loading');
      void load();
    } else {
      publish(receipt);
      setResult('saved');
    }
  }

  return {
    snapshot, status, result, busy, preview, canSelect, confirm,
    ask(choice: ModelChoice) {
      const data = snapshot();
      if (busy() || pending || preview() || !data) return;
      pause();
      setPreview({ choice, expected: data.selected });
    },
    cancel() { setPreview(undefined); schedule(); },
    reload() {
      setResult(undefined);
      setStatus('loading');
      setSnapshot(undefined);
      void load();
    },
  };
}
export type ModelSource = ReturnType<typeof createModelSource>;
