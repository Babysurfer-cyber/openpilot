import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '선택 다운로드', save: '다운로드', file: (name: string) => `${name} 다운로드`, cancel: '취소', types: '원본 파일', single: '개별 파일',
  front: '전방 영상 (fcamera)', wide: '광각 영상 (ecamera)', rlog: '전체 로그 (rlog)', driver: '운전자 영상 (dcamera)',
  video: '일반 영상 (qcamera)', qlog: '요약 로그 (qlog)',
  files: (n: number) => `파일 ${n}개`, absent: '없음',
  missing: (n: number) => `${n}개 구간에 파일이 없습니다.`,
  choose: '파일 종류를 하나 이상 선택하세요.', none: '선택한 종류의 파일이 없습니다.',
  error: '다운로드할 파일을 확인하지 못했습니다.', gone: '선택한 구간이 기기에 더 이상 없습니다.',
  removed: (n: number) => `그사이 지워진 구간 ${n}개는 뺐습니다.`,
  range: '기간별 전체 다운로드', zone: '한국 표준시 (KST, UTC+9)',
  whole: '선택 시간과 겹치는 원본 구간 전체가 포함됩니다. 앞뒤 영상과 위치 정보가 들어갈 수 있습니다.',
  start: '시작', startDate: '시작 날짜', startTime: '시작 시각', end: '종료', endDate: '종료 날짜', endTime: '종료 시각',
  check: '파일 확인', checking: '저장된 파일을 확인하는 중…', order: '종료 시각은 시작 시각보다 늦어야 합니다.',
  empty: '이 기간에 선택한 종류의 파일이 없습니다.', tar: 'TAR 다운로드',
  included: '실제 포함 구간 (KST)', gaps: '요청 범위에서 빠진 구간 (KST)', lacking: '누락된 파일',
  lack: (kind: string, n: number) => `${kind} · ${n}개 구간`,
  untimed: (n: number) => `저장된 구간 중 ${n}개의 기록 시각을 확인할 수 없습니다.`,
};

type Labels = typeof ko;

const en: Labels = {
  title: 'Download selected', save: 'Download', file: name => `Download ${name}`, cancel: 'Cancel', types: 'Original files', single: 'Individual files',
  front: 'Front video (fcamera)', wide: 'Wide video (ecamera)', rlog: 'Full log (rlog)', driver: 'Driver video (dcamera)',
  video: 'Standard video (qcamera)', qlog: 'Reduced log (qlog)',
  files: n => n === 1 ? '1 file' : `${n} files`, absent: 'None',
  missing: n => n === 1 ? 'Missing in 1 segment.' : `Missing in ${n} segments.`,
  choose: 'Select at least one file type.', none: 'No files available for the selected types.',
  error: 'Could not check which files are available.', gone: 'The selected segments are no longer on the device.',
  removed: n => n === 1 ? 'Left out 1 segment that was removed meanwhile.' : `Left out ${n} segments that were removed meanwhile.`,
  range: 'Download a time range', zone: 'Korea Standard Time (KST, UTC+9)',
  whole: 'Includes whole original segments and may include additional footage and location data.',
  start: 'Start', startDate: 'Start date', startTime: 'Start time', end: 'End', endDate: 'End date', endTime: 'End time',
  check: 'Check files', checking: 'Checking recordings…', order: 'The end must be after the start.',
  empty: 'No selected files are available in this range.', tar: 'Download TAR',
  included: 'Included recording ranges (KST)', gaps: 'Uncovered requested times (KST)', lacking: 'Unavailable files',
  lack: (kind, n) => `${kind} · ${n === 1 ? '1 segment' : n + ' segments'}`,
  untimed: n => n === 1 ? '1 stored segment has no usable timestamp.' : `${n} stored segments have no usable timestamp.`,
};

const zh: Labels = {
  title: '下载所选', save: '下载', file: name => `下载 ${name}`, cancel: '取消', types: '原始文件', single: '单个文件',
  front: '前视视频 (fcamera)', wide: '广角视频 (ecamera)', rlog: '完整日志 (rlog)', driver: '驾驶员视频 (dcamera)',
  video: '普通视频 (qcamera)', qlog: '精简日志 (qlog)',
  files: n => `${n} 个文件`, absent: '无',
  missing: n => `${n} 个片段缺少文件。`,
  choose: '请至少选择一种文件类型。', none: '所选类型没有可用文件。',
  error: '无法确认可下载的文件。', gone: '所选片段已不在设备上。',
  removed: n => `已排除期间被删除的 ${n} 个片段。`,
  range: '按时段下载全部', zone: '韩国标准时间 (KST, UTC+9)',
  whole: '下载与所选时段重叠的完整原始片段，可能包含该时段前后的视频及位置信息。',
  start: '开始', startDate: '开始日期', startTime: '开始时间', end: '结束', endDate: '结束日期', endTime: '结束时间',
  check: '检查文件', checking: '正在检查记录…', order: '结束时间必须晚于开始时间。',
  empty: '此时段内没有所选类型的文件。', tar: '下载 TAR',
  included: '实际包含的时段 (KST)', gaps: '请求内未覆盖的时段 (KST)', lacking: '缺失文件',
  lack: (kind, n) => `${kind} · ${n} 个片段`,
  untimed: n => `有 ${n} 个已存储片段缺少可用的时间戳。`,
};

export const downloadLabels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
