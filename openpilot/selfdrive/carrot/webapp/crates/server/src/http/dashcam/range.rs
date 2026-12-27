//! Every recording of a time range, for example a whole drive or a whole day.
use super::{Dashcam, ErrorCode, Response, archive, zip::korean};
use crate::dashcam::sources::kind_of;
use carrot_platform::dashcam::{DownloadFile, RangePlan, RangeSegment};
use carrot_protocol::dashcam::{
    DashcamKind, DashcamRangeMissing, DashcamRangePreview, DashcamSpan,
};
use serde_json::{Map, Value, json};

/// Offered kinds in the order of the archive, with their names in the manifest.
const KINDS: [(DashcamKind, &str); 4] = [
    (DashcamKind::Front, "road"),
    (DashcamKind::Wide, "wide"),
    (DashcamKind::Video, "qcamera"),
    (DashcamKind::Rlog, "rlog"),
];
// The last second of the year 9999 in Korea. A file name has room for no more.
const LATEST: u64 = 253_402_268_399;

pub(super) struct Range {
    start: u64,
    end: u64,
    kinds: Vec<(DashcamKind, &'static str)>,
    pub plan: RangePlan,
}

fn parse(query: Option<String>) -> Option<(u64, u64, Vec<DashcamKind>)> {
    let query = query?.replace("%2C", ",").replace("%2c", ",");
    let (mut start, mut end, mut kinds) = (None, None, None);
    for field in query.split('&') {
        let (key, value) = field.split_once('=')?;
        match key {
            "start" if start.is_none() => start = Some(value.parse::<u64>().ok()?),
            "end" if end.is_none() => end = Some(value.parse::<u64>().ok()?),
            "kinds" if kinds.is_none() => kinds = Some(super::download::kinds(value)?),
            _ => return None,
        }
    }
    let (start, end, kinds) = (start?, end?, kinds?);
    let offered = |kind| KINDS.iter().any(|(offer, _)| *offer == kind);
    (start < end && end <= LATEST && kinds.iter().copied().all(offered))
        .then_some((start, end, kinds))
}

impl Range {
    async fn read(source: Dashcam, query: Option<String>) -> Result<Self, ErrorCode> {
        let (start, end, wanted) = parse(query).ok_or(ErrorCode::InvalidRequest)?;
        let kinds: Vec<_> = KINDS
            .into_iter()
            .filter(|(kind, _)| wanted.contains(kind))
            .collect();
        let order: Vec<_> = kinds.iter().map(|(kind, _)| *kind).collect();
        let plan = source.range_plan(start, end, &order).await?;
        Ok(Self {
            start,
            end,
            kinds,
            plan,
        })
    }

    fn missing(&self, kind: DashcamKind) -> usize {
        let lacks = |item: &&RangeSegment| !item.files.iter().any(|f| kind_of(f.kind) == kind);
        self.plan.segments.iter().filter(lacks).count()
    }

    fn files(&self) -> impl Iterator<Item = &DownloadFile> {
        self.plan.segments.iter().flat_map(|item| &item.files)
    }

    fn bytes(&self) -> u64 {
        self.files().map(|file| file.size).sum()
    }

    /// Recorded spans, and the requested time that none of them covers.
    fn coverage(&self) -> (Vec<DashcamSpan>, Vec<DashcamSpan>) {
        let mut included: Vec<DashcamSpan> = Vec::new();
        let mut gaps = Vec::new();
        let mut covered = self.start;
        for item in self.plan.segments.iter().filter(|s| !s.files.is_empty()) {
            match included.last_mut() {
                Some(last) if item.start <= last.end => last.end = last.end.max(item.end),
                _ => included.push(DashcamSpan {
                    start: item.start,
                    end: item.end,
                }),
            }
            if item.start > covered {
                gaps.push(DashcamSpan {
                    start: covered,
                    end: item.start,
                });
            }
            covered = covered.max(item.end);
        }
        if covered < self.end {
            gaps.push(DashcamSpan {
                start: covered,
                end: self.end,
            });
        }
        (included, gaps)
    }

    pub(super) fn filename(&self) -> String {
        let [start, end] = [self.start, self.end].map(|epoch| {
            let [year, month, day, hour, minute, second] = korean(epoch);
            format!("{year:04}{month:02}{day:02}-{hour:02}{minute:02}{second:02}")
        });
        format!("carrot-{start}_{end}-KST.tar")
    }

    /// Describes what the archive really holds. The names are those of earlier archives.
    pub(super) fn manifest(&self, omitted: &[DownloadFile]) -> Vec<u8> {
        let name = |file: &DownloadFile| {
            let kind = kind_of(file.kind);
            let named = self.kinds.iter().find(|(offer, _)| *offer == kind);
            named.map_or("", |(_, name)| *name)
        };
        let span = |s: &DashcamSpan| json!({"startEpoch": s.start, "endEpoch": s.end});
        let spans = |list: &[DashcamSpan]| list.iter().map(span).collect::<Vec<_>>();
        let segments: Vec<_> = self
            .plan
            .segments
            .iter()
            .map(|item| {
                let files: Map<_, _> = item
                    .files
                    .iter()
                    .map(|file| (name(file).to_owned(), Value::from(file.name)))
                    .collect();
                let missing: Vec<_> = self
                    .kinds
                    .iter()
                    .map(|(_, name)| *name)
                    .filter(|name| !files.contains_key(*name))
                    .collect();
                json!({
                    "segment": item.segment, "startEpoch": item.start, "endEpoch": item.end,
                    "files": files, "missing": missing,
                })
            })
            .collect();
        let (included, gaps) = self.coverage();
        let missing: Map<_, _> = self
            .kinds
            .iter()
            .map(|(kind, name)| ((*name).to_owned(), self.missing(*kind).into()))
            .collect();
        let omitted: Vec<_> = omitted
            .iter()
            .map(|file| json!({"segment": file.segment, "kind": name(file), "file": file.name}))
            .collect();
        let manifest = json!({
            "requested": span(&DashcamSpan { start: self.start, end: self.end }),
            "kinds": self.kinds.iter().map(|(_, name)| *name).collect::<Vec<_>>(),
            "segments": segments,
            "included": spans(&included),
            "gaps": spans(&gaps),
            "untimedCount": self.plan.untimed,
            "missing": missing,
            "fileCount": self.files().count(),
            "bytes": self.bytes(),
            "omittedWhileStreaming": omitted,
        });
        format!("{manifest:#}").into_bytes()
    }
}

pub(super) async fn preview(
    source: Dashcam,
    query: Option<String>,
) -> Result<DashcamRangePreview, ErrorCode> {
    let range = Range::read(source, query).await?;
    let (included, gaps) = range.coverage();
    let missing = range.kinds.iter().map(|&(kind, _)| DashcamRangeMissing {
        kind,
        segments: range.missing(kind),
    });
    let recorded = |item: &&RangeSegment| !item.files.is_empty();
    Ok(DashcamRangePreview {
        segments: range.plan.segments.iter().filter(recorded).count(),
        files: range.files().count(),
        bytes: range.bytes(),
        missing: missing.filter(|item| item.segments > 0).collect(),
        included,
        gaps,
        untimed: range.plan.untimed,
    })
}

pub(super) async fn attachment(
    source: Dashcam,
    query: Option<String>,
    head: bool,
) -> Result<Response, ErrorCode> {
    archive::serve_range(Range::read(source, query).await?, head)
}

#[cfg(test)]
mod tests;
