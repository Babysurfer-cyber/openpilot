//! Original recordings of a time range. A range can span several trips.
use super::snapshot::SegmentDirectory;
use super::{Catalog, DownloadFile, Error, SourceKind, timed};
use std::path::Path;
use std::sync::Arc;

#[derive(Debug)]
pub struct RangePlan {
    /// In time order, including segments for which every source is missing.
    pub segments: Vec<RangeSegment>,
    /// Stored segments that cannot be placed in time.
    pub untimed: usize,
}

#[derive(Debug)]
pub struct RangeSegment {
    pub segment: String,
    pub start: u64,
    pub end: u64,
    /// In the requested order of kinds.
    pub files: Vec<DownloadFile>,
}

impl Catalog {
    pub fn range(
        &mut self,
        start: u64,
        end: u64,
        kinds: &[SourceKind],
    ) -> Result<RangePlan, Error> {
        if start >= end || kinds.is_empty() {
            return Err(Error::Invalid);
        }
        let mut plan = RangePlan {
            segments: Vec::new(),
            untimed: 0,
        };
        let root: Arc<Path> = self.root.as_path().into();
        let view = match self.view() {
            // Nothing has been recorded yet.
            Err(Error::Missing) => return Ok(plan),
            other => other?,
        };
        for (_, names) in view.groups() {
            for item in timed(&view, names, 0..names.len()) {
                if item.end == 0 {
                    plan.untimed += 1;
                } else if item.start < end && item.end > start {
                    let files =
                        SegmentDirectory::files(&root, &view, &item.segment, |dir, source| {
                            kinds
                                .iter()
                                .filter_map(|&kind| {
                                    DownloadFile::find(dir, source, &item.segment, kind)
                                })
                                .collect()
                        });
                    plan.segments.push(RangeSegment {
                        segment: item.segment,
                        start: item.start,
                        end: item.end,
                        files,
                    });
                }
            }
        }
        plan.segments
            .sort_by(|a, b| (a.start, a.end, &a.segment).cmp(&(b.start, b.end, &b.segment)));
        Ok(plan)
    }
}
