import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, Skeleton, TabPanel, Tabs } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import { VisionPanel } from '../vision';
import { labels } from './labels';
import { LibraryPanel } from './LibraryPanel';
import { createModelSource } from './source';
import './models.css';

type Panel = 'library' | 'onnx';
type Props = { locale: Locale; features: Capabilities | undefined; panel: Panel; open: (href: string) => void };

export function ModelsView(props: Props) {
  const t = () => labels[props.locale];
  const source = createModelSource(() => props.features, () => props.panel === 'library');
  return (
    <section class="device-models" aria-label={t().title}>
      <Tabs idPrefix="models" class="device-models__tabs" ariaLabel={t().title} value={props.panel}
        items={[{ value: 'library', label: t().library }, { value: 'onnx', label: 'ONNX' }]}
        onChange={panel => props.open('/system/models?panel=' + panel)} />
      <TabPanel idPrefix="models" class="device-models__panel" value="library" active={props.panel === 'library'}>
        <Show when={props.panel === 'library'}>
          <Show when={source.status() === 'loading'}>
            <div role="status" class="device-models__group">
              <span class="cw-supporting-text">{t().loading}</span>
              <Skeleton shape="text" />
            </div>
          </Show>
          <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
          <Show when={source.status() === 'error'}>
            <div class="app-prefs-group__actions" data-action="refresh">
              <p role="alert">{t().error}</p>
              <Button size="sm" onClick={source.reload}>{t().retry}</Button>
            </div>
          </Show>
          <p role="status" data-result={source.busy() ? 'saving' : source.result()}>
            {source.busy() ? t().saving : source.result() === 'saved' ? t().saved : ''}</p>
          <Show when={source.result() !== 'saved' && source.result()}>{state => <p role="alert">{t()[state()]}</p>}</Show>
          <Show when={source.snapshot()}>{data => <>
            <Show when={!source.canSelect()}><p class="cw-supporting-text">{t().readOnly}</p></Show>
            <LibraryPanel data={data()} t={t()} source={source} />
          </>}</Show>
        </Show>
      </TabPanel>
      <TabPanel idPrefix="models" class="device-models__panel" value="onnx" active={props.panel === 'onnx'}>
        <Show when={props.panel === 'onnx'}><VisionPanel locale={props.locale} features={props.features} /></Show>
      </TabPanel>
      <Show keyed when={source.preview()}>{({ choice }) =>
        <ConfirmDialog variant="primary" title={t().use} lead={choice.name}
          body={choice.downloaded ? t().hint : t().hintDownload}
          confirmLabel={t().confirm} cancelLabel={t().cancel} closeLabel={t().close} disabled={source.busy()}
          onConfirm={() => void source.confirm()} onClose={source.cancel} />
      }</Show>
    </section>
  );
}
