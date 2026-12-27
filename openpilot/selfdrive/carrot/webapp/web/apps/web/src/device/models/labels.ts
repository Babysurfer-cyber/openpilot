import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '모델 및 진단', library: '모델', models: '주행 모델',
  current: '이번 부팅', pending: '다음 부팅', selected: '선택됨',
  local: '다운로드한 모델만', empty: '일치하는 모델이 없습니다.', use: '다음 부팅에 사용',
  loading: '모델 정보를 불러오는 중입니다.', error: '모델 정보를 불러오지 못했습니다.',
  unsupported: '이 기기에서는 모델 조회를 지원하지 않습니다.', readOnly: '모델 선택은 읽기 전용입니다.',
  retry: '다시 시도', close: '닫기', cancel: '취소', confirm: '선택',
  saving: '저장 중입니다.', saved: '저장했습니다. 재부팅하면 적용됩니다.',
  failed: '변경 결과를 확인하지 못했습니다. 최신 상태를 확인하세요.',
  conflict: '기기 상태가 바뀌었습니다. 다시 확인한 뒤 선택하세요.', forbidden: '이 기기에서 변경을 허용하지 않습니다.',
  hint: '재부팅하면 적용됩니다. Scarab과 K-model Nav는 처음 사용할 때 컴파일합니다.',
  hintDownload: '시동이 꺼져 있고 인터넷에 연결되어 있을 때 다운로드합니다. 다운로드가 끝난 뒤 재부팅하면 적용됩니다.',
  startFailed: '선택한 모델을 시작할 수 없어 CD210을 사용합니다.',
  missing: 'sunnypilot 모델 파일이 없어 Scarab을 사용합니다.',
  progress: '다운로드 중',
  offline: 'sunnypilot 모델은 시동이 꺼져 있고 인터넷에 연결되어 있을 때 다운로드합니다.',
  noo: 'NOO 지원', noNav: 'NOO 미지원', downloaded: '다운로드됨', download: '다운로드 필요', downloading: '다운로드 중',
};

export type Labels = typeof ko;
const en: Labels = {
  title: 'Models and diagnostics', library: 'Models', models: 'Driving models',
  current: 'This boot', pending: 'Next boot', selected: 'Selected',
  local: 'Downloaded only', empty: 'No matching models.', use: 'Use on next boot',
  loading: 'Loading models…', error: 'Could not load model information.',
  unsupported: 'Model information is unavailable on this device.', readOnly: 'Model selection is read-only.',
  retry: 'Retry', close: 'Close', cancel: 'Cancel', confirm: 'Select',
  saving: 'Saving…', saved: 'Saved. Restart comma to apply.',
  failed: 'Could not confirm the change. Check the latest status.',
  conflict: 'Device state changed. Review the latest values before choosing again.', forbidden: 'This device does not allow this change.',
  hint: 'Restart comma to apply. Scarab and K-model Nav compile on first use.',
  hintDownload: 'It downloads while the ignition is off and comma is online. Restart comma after the download to apply.',
  startFailed: 'The selected model could not start. Using CD210.',
  missing: 'The sunnypilot model is not downloaded. Using Scarab.',
  progress: 'Downloading',
  offline: 'sunnypilot models download while the ignition is off and comma is online.',
  noo: 'NOO supported', noNav: 'No NOO', downloaded: 'Downloaded', download: 'Needs download', downloading: 'Downloading',
};

const zh: Labels = {
  title: '模型与诊断', library: '模型', models: '驾驶模型',
  current: '本次启动', pending: '下次启动', selected: '已选择',
  local: '仅已下载的模型', empty: '没有匹配的模型。', use: '下次启动使用',
  loading: '正在读取模型信息…', error: '无法读取模型信息。',
  unsupported: '此设备不支持读取模型信息。', readOnly: '模型选择为只读。',
  retry: '重试', close: '关闭', cancel: '取消', confirm: '选择',
  saving: '正在保存…', saved: '已保存。重启 comma 后生效。',
  failed: '无法确认更改结果。请查看最新状态。',
  conflict: '设备状态已改变。请确认最新内容后重新选择。', forbidden: '此设备不允许更改。',
  hint: '重启 comma 后生效。Scarab 和 K-model Nav 首次使用时需要编译。',
  hintDownload: '熄火且联网时下载。下载完成后重启 comma 生效。',
  startFailed: '所选模型无法启动，正在使用 CD210。',
  missing: '没有 sunnypilot 模型文件，正在使用 Scarab。',
  progress: '正在下载',
  offline: 'sunnypilot 模型在熄火且联网时下载。',
  noo: '支持 NOO', noNav: '不支持 NOO', downloaded: '已下载', download: '需要下载', downloading: '正在下载',
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
