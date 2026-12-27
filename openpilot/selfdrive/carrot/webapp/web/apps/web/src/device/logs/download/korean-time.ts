// Drives are recorded in Korea. A browser set to another zone must not move the range.
const offset = 9 * 60 * 60;

/** Values of a date and a time input. */
export function koreanFields(epoch: number) {
  const text = new Date((epoch + offset) * 1000).toISOString();
  return { date: text.slice(0, 10), time: text.slice(11, 19) };
}

export function koreanTime(epoch: number) {
  const { date, time } = koreanFields(epoch);
  return date + ' ' + time;
}

/** Undefined for an incomplete input. A time input leaves out zero seconds. */
export function koreanEpoch(date: string, time: string) {
  const epoch = Date.parse(`${date}T${time}+09:00`) / 1000;
  return Number.isFinite(epoch) ? epoch : undefined;
}

export function koreanDay(now: number) {
  const start = koreanEpoch(koreanFields(now).date, '00:00:00')!;
  return { start, end: start + 24 * 60 * 60 };
}
