import { createMemo, createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import type { DashcamFile, DashcamRangePreview } from '@carrot/protocol';
import { Button, Checkbox, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { koreanDay, koreanEpoch, koreanFields, koreanTime } from './korean-time';
import { downloadLabels } from './labels';
import { previewRange, ranged, rangeUrl, type Range } from './session';
import './download.css';

type Kind = DashcamFile['kind'];
type Bounds = { start?: number; end?: number };
type Result = 'checking' | 'order' | 'choose' | 'error' | { range: Range; plan: DashcamRangePreview };

/** Every recording between two times as one archive, for example a whole drive or a whole day. */
export function RangeDialog(props: { locale: Locale; bounds: Bounds; source?: string; close: () => void }) {
  const t = () => downloadLabels[props.locale];
  const day = koreanDay(Math.floor(Date.now() / 1000));
  const { start, end } = props.bounds;
  const known = !!start && !!end && start < end;
  const [from, setFrom] = createSignal(koreanFields(known ? Math.floor(start) : day.start));
  const [until, setUntil] = createSignal(koreanFields(known ? Math.ceil(end) : day.end));
  const [kinds, setKinds] = createSignal(ranged);
  const [result, setResult] = createSignal<Result>();
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  // A link must never offer a range other than the one on screen.
  function changed() {
    request?.abort();
    setResult(undefined);
  }

  async function check() {
    changed();
    const start = koreanEpoch(from().date, from().time);
    const end = koreanEpoch(until().date, until().time);
    if (start === undefined || end === undefined || start >= end) return setResult('order');
    if (!kinds().length) return setResult('choose');
    const range = { start, end, kinds: kinds() };
    const { signal } = request = new AbortController();
    setResult('checking');
    try {
      const plan = await previewRange(range, signal);
      if (!signal.aborted) setResult({ range, plan });
    } catch {
      if (!signal.aborted) setResult('error');
    }
  }
  onSettled(() => { if (known) void check(); });

  const checked = createMemo(() => {
    const value = result();
    return typeof value === 'object' ? value : undefined;
  });
  const status = () => {
    const value = result();
    if (typeof value === 'object') {
      const { segments, files, bytes } = value.plan;
      return files ? [labels[props.locale].segments(segments), t().files(files), fileSize(bytes, props.locale)].join(' · ') : t().empty;
    }
    return value === 'checking' ? undefined : value && t()[value];
  };
  const Moment = (moment: { which: 'start' | 'end'; value: ReturnType<typeof koreanFields>; set: (value: ReturnType<typeof koreanFields>) => void }) => (
    <fieldset class="log-download__scope">
      <legend>{t()[moment.which]}</legend>
      <div class="log-download__moment">
        <input class="log-download__field" type="date" required aria-label={t()[`${moment.which}Date`]} value={moment.value.date}
          onInput={event => { moment.set({ ...moment.value, date: event.currentTarget.value }); changed(); }} />
        <input class="log-download__field" type="time" step="1" required aria-label={t()[`${moment.which}Time`]} value={moment.value.time}
          onInput={event => { moment.set({ ...moment.value, time: event.currentTarget.value }); changed(); }} />
      </div>
    </fieldset>
  );
  const Spans = (list: { name: 'included' | 'gaps'; spans: DashcamRangePreview['gaps'] }) => (
    <Show when={list.spans.length}>
      <div data-range={list.name}>
        <p class="cw-supporting-text">{t()[list.name]}</p>
        <ul class="log-download__spans">
          <For each={list.spans}>{span => <li>{koreanTime(span.start)} – {koreanTime(span.end)}</li>}</For>
        </ul>
      </div>
    </Show>
  );

  return (
    <Dialog open class="log-download log-download--range" title={t().range} closeLabel={labels[props.locale].close} onClose={props.close}
      footer={<>
        <Button variant={checked()?.plan.files ? 'secondary' : 'primary'} disabled={result() === 'checking'}
          onClick={() => void check()}>{t().check}</Button>
        <Show when={checked()?.plan.files ? checked() : undefined}>{data =>
          <a class="cw-btn cw-btn--primary" download="" href={rangeUrl(data().range)}>{t().tar}</a>
        }</Show>
      </>}>
      <Show when={props.source}><p class="log-download__source">{props.source}</p></Show>
      <p class="cw-supporting-text">{t().zone}</p>
      <Moment which="start" value={from()} set={setFrom} />
      <Moment which="end" value={until()} set={setUntil} />
      <fieldset class="log-download__scope">
        <legend>{t().types}</legend>
        <For each={ranged}>{(kind: Kind) =>
          <Checkbox label={t()[kind]} checked={kinds().includes(kind)} onChange={value => {
            setKinds(previous => ranged.filter(item => item === kind ? value : previous.includes(item)));
            changed();
          }} />
        }</For>
      </fieldset>
      <p class="cw-supporting-text">{t().whole}</p>
      <div class="log-download__result" aria-live="polite">
        <Show when={result() === 'checking'}><span role="status"><Spinner size="sm" /> {t().checking}</span></Show>
        <Show when={status()}>{text => <p data-range="status">{text()}</p>}</Show>
        <Show when={checked()}>{data => <>
          <Spans name="included" spans={data().plan.included} />
          <Spans name="gaps" spans={data().plan.gaps} />
          <Show when={data().plan.missing.length}>
            <div data-range="missing">
              <p class="cw-supporting-text">{t().lacking}</p>
              <ul class="log-download__spans">
                <For each={data().plan.missing}>{item => <li>{t().lack(t()[item.kind], item.segments)}</li>}</For>
              </ul>
            </div>
          </Show>
          <Show when={data().plan.untimed}><p class="cw-supporting-text" data-range="untimed">{t().untimed(data().plan.untimed)}</p></Show>
        </>}</Show>
      </div>
    </Dialog>
  );
}
