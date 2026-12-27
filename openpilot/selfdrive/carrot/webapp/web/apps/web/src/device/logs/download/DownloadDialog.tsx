import { createEffect, createMemo, createSignal, For, Show, untrack } from 'solid-js';
import { dashcamVideoUrl, type DashcamDownloadPreview, type DashcamFile } from '@carrot/protocol';
import { Button, Checkbox, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { downloadLabels } from './labels';
import { defaults, downloadUrl, previewDownload, selectable } from './session';
import { refreshed, type SegmentSelection } from '../snapshot';
import './download.css';

type Kind = DashcamFile['kind'];

export function DownloadDialog(props: {
  locale: Locale; selection: SegmentSelection; single: boolean; convert: boolean; close: () => void; done?: () => void;
}) {
  const t = () => downloadLabels[props.locale];
  const logs = () => labels[props.locale];
  const [selection, setSelection] = createSignal(untrack(() => props.selection));
  // The low-resolution original is a transport stream that phones cannot open or save to their gallery.
  const clip = () => {
    const { route, all, ids } = selection();
    return props.convert && !all && ids.length === 1 ? route + '--' + ids[0] : undefined;
  };
  // Replacing the link during its click would cancel the download.
  const saved = () => { window.setTimeout(() => { props.close(); props.done?.(); }); };
  const [attempt, retry] = createSignal(0);
  const [preview, setPreview] = createSignal<DashcamDownloadPreview>();
  const [failed, setFailed] = createSignal<'error' | 'gone'>();
  const [kinds, setKinds] = createSignal(defaults);

  createEffect(() => ({ chosen: props.selection, attempt: attempt() }), ({ chosen, attempt }) => {
    const request = new AbortController();
    const { signal } = request;
    setFailed(undefined);
    setPreview(undefined);
    void (async () => {
      // The device refuses a list it no longer has, however often it is asked.
      const current = attempt ? await refreshed(chosen, signal) : chosen;
      const data = current && await previewDownload(current, signal);
      if (signal.aborted) return;
      if (!current || !data) return setFailed('gone');
      setSelection(current);
      setPreview(data);
    })().catch(() => {
      if (!signal.aborted) setFailed('error');
    });
    return () => request.abort();
  });

  function toggle(kind: Kind, checked: boolean) {
    setKinds(previous => selectable.filter(key => key === kind ? checked : previous.includes(key)));
  }

  const option = (kind: Kind) => preview()?.options.find(item => item.kind === kind);
  const describe = (kind: Kind) => {
    const item = option(kind);
    if (!item) return;
    if (!item.files) return t().absent;
    const size = [t().files(item.files), fileSize(item.bytes, props.locale)];
    if (item.missing.length) size.push(t().missing(item.missing.length));
    return size.join(' · ');
  };
  const plan = createMemo(() => {
    const selected = preview()?.options.filter(item => kinds().includes(item.kind)) ?? [];
    const files = selected.reduce((sum, item) => sum + item.files, 0);
    const bytes = selected.reduce((sum, item) => sum + item.bytes, 0);
    return { files, bytes };
  });
  const summary = () => {
    if (!kinds().length) return t().choose;
    const { files, bytes } = plan();
    if (!files) return t().none;
    return [logs().segments(selection().count), t().files(files), fileSize(bytes, props.locale)].join(' · ');
  };

  // Exclusions and whole trips only show the new number of segments.
  const removed = () => props.selection.all ? 0 : props.selection.count - selection().count;

  return (
    <Dialog open class="log-download" title={t().title} closeLabel={logs().close} onClose={props.close}
      footer={<>
        <Button onClick={props.close}>{t().cancel}</Button>
        <Show when={plan().files ? preview() : undefined} fallback={<Button variant="primary" disabled>{t().save}</Button>}>
          {data => <a class="cw-btn cw-btn--primary" download="" href={downloadUrl(selection(), data().stamp, kinds())}
            onClick={saved}>
            {t().save}
          </a>}
        </Show>
      </>}>
      <Show when={!failed()} fallback={
        <div class="device-logs__status">
          <span role="alert">{failed() === 'gone' ? t().gone : t().error}</span>
          <Button size="sm" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>
        </div>
      }>
        <fieldset class="log-download__scope">
          <legend>{t().types}</legend>
          <For each={selectable}>{kind => {
            const none = () => option(kind)?.files === 0;
            return <Checkbox label={t()[kind]} checked={kinds().includes(kind) && !none()} disabled={none()}
              onChange={checked => toggle(kind, checked)} description={describe(kind)} />;
          }}</For>
        </fieldset>
        <Show when={preview()} fallback={
          <LoadingDelay><span role="status"><Spinner size="sm" /> {logs().loading}</span></LoadingDelay>
        }>{data => <>
          <p class="log-download__summary cw-supporting-text" role="status">{summary()}</p>
          <Show when={removed()}>
            <p class="log-download__summary cw-supporting-text">{t().removed(removed())}</p>
          </Show>
          <Show when={props.single}>
            <details class="log-download__single">
              <summary>{t().single} · {selection().route}--{selection().ids[0]}</summary>
              <For each={selectable}>{kind => (
                <Show when={option(kind)?.files} fallback={<Button size="sm" disabled>{t()[kind]}</Button>}>
                  <a class="cw-btn cw-btn--sm" data-download-kind={kind} onClick={saved}
                    download={kind === 'video' && clip() ? clip() + '.mp4' : ''}
                    href={kind === 'video' && clip() ? dashcamVideoUrl(clip()!) : downloadUrl(selection(), data().stamp, [kind])}>
                    {t()[kind]}
                  </a>
                </Show>
              )}</For>
            </details>
          </Show>
        </>}</Show>
      </Show>
    </Dialog>
  );
}
