//! A download preview retains identities, never the recording handles or bytes.
use super::snapshot::{SegmentDirectory, Snapshot, Stamp};
use super::{Catalog, Directory, Error, SourceKind};
use crate::transfer::Transfer;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;

#[derive(Debug)]
pub struct DownloadPlan {
    /// In catalog order, including segments for which every source is missing.
    pub segments: Vec<String>,
    pub indices: Vec<u32>,
    pub files: Vec<DownloadFile>,
    pub stamp: String,
}

#[derive(Clone, Debug)]
pub struct DownloadFile {
    pub segment: String,
    pub kind: SourceKind,
    pub name: &'static str,
    pub size: u64,
    snapshot: Snapshot,
}

impl DownloadFile {
    pub(super) fn find(
        dir: &Directory,
        source: &Arc<SegmentDirectory>,
        segment: &str,
        kind: SourceKind,
    ) -> Option<Self> {
        let (name, _, metadata) = kind.recording(dir)?;
        Some(Self {
            segment: segment.to_owned(),
            kind,
            name,
            size: metadata.len(),
            snapshot: source.snapshot(&metadata),
        })
    }

    /// Unix seconds of the last write.
    pub fn modified(&self) -> u64 {
        self.snapshot.modified()
    }

    pub fn transfer(&self) -> Result<Transfer<File>, Error> {
        self.snapshot.transfer(self.name, self.size)
    }
}

impl Catalog {
    pub fn download(
        &mut self,
        route: &str,
        revision: &str,
        all: bool,
        ids: &[String],
    ) -> Result<DownloadPlan, Error> {
        let root: Arc<Path> = self.root.as_path().into();
        let view = self.view()?;
        let selected = view.selected(route, revision, all, ids)?;
        let mut segments = Vec::with_capacity(selected.len());
        let mut indices = Vec::with_capacity(selected.len());
        let mut files = Vec::new();
        let mut stamp = Stamp::default();
        for item in selected {
            let segment = &item.segment;
            segments.push(segment.clone());
            indices.push(item.index);
            stamp.segment(segment);
            let recordings = SegmentDirectory::files(&root, &view, segment, |dir, source| {
                SourceKind::ALL
                    .into_iter()
                    .filter_map(|kind| DownloadFile::find(dir, source, segment, kind))
                    .collect()
            });
            for file in recordings {
                stamp.file(file.name, file.size, &file.snapshot)?;
                files.push(file);
            }
        }
        Ok(DownloadPlan {
            segments,
            indices,
            files,
            stamp: stamp.finish(),
        })
    }
}
