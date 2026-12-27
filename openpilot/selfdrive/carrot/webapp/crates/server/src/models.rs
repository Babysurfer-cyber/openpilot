//! Driving models. The device's own selection code lists and changes them; this only runs it.
use carrot_protocol::{
    ErrorCode::{self, Conflict, InvalidRequest, Unavailable},
    models::{ModelSelection, ModelSnapshot},
};
use std::{path::PathBuf, process::Stdio, time::Duration};
use tokio::{process::Command, sync::Mutex, time::timeout};

const RUNNER: &str = include_str!("models.py");
/// Python starts slowly while the car drives.
const DEADLINE: Duration = Duration::from_secs(20);

pub struct Models {
    python: PathBuf,
    checkout: PathBuf,
    /// One interpreter at a time. A change also compares and writes in one turn.
    turn: Mutex<()>,
}

impl Models {
    pub fn new(python: PathBuf, checkout: PathBuf) -> Self {
        Self {
            python,
            checkout,
            turn: Mutex::default(),
        }
    }

    /// Reads the choices, after an optional change for the next boot.
    pub(crate) async fn run(
        &self,
        change: Option<ModelSelection>,
    ) -> Result<ModelSnapshot, ErrorCode> {
        let _turn = self.turn.lock().await;
        let mut command = Command::new(&self.python);
        command.args(["-c", RUNNER]);
        if let Some(change) = &change {
            let plain = |id: &str| {
                (1..=200).contains(&id.len()) && id.bytes().all(|byte| byte.is_ascii_graphic())
            };
            if !plain(&change.id) || !plain(&change.expected) {
                return Err(InvalidRequest);
            }
            command.args([&change.id, &change.expected]);
        }
        command
            // Python puts the working directory first in its import path.
            .current_dir(&self.checkout)
            .stdin(Stdio::null())
            .kill_on_drop(true);
        let output = timeout(DEADLINE, command.output())
            .await
            .map_err(|_| Unavailable)?
            .map_err(|_| Unavailable)?;
        match output.status.code() {
            Some(0) => serde_json::from_slice(&output.stdout).map_err(|_| Unavailable),
            Some(2) => Err(InvalidRequest),
            Some(3) => Err(Conflict),
            _ => Err(Unavailable),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    const SELECTION: &str = r#"
chosen = ['scarab']
def status(params):
  print('noise')
  return {'effective': 'scarab', 'effective_name': 'Scarab', 'pending': chosen[0], 'pending_name': chosen[0],
          'selected': chosen[0], 'choices': [{'id': 'scarab', 'name': 'Scarab', 'noo': False, 'downloaded': True}],
          'downloading': '', 'downloading_name': '', 'active_sunnypilot': '', 'failed': False,
          'sunnypilot_missing': False, 'acknowledgment': 'thanks'}
def select(params, choice):
  if choice == 'unknown':
    raise ValueError('unknown driving model')
  chosen[0] = choice
"#;

    #[tokio::test]
    async fn the_devices_own_code_lists_and_changes_the_choices() {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-models-{id:016x}"));
        let write = |name: &str, text: &str| {
            let path = root.join("openpilot").join(name);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, text).unwrap();
        };
        write("common/params.py", "class Params: pass\n");
        write("sunnypilot/models/selection.py", SELECTION);
        let models = Models::new("python3".into(), root.clone());
        let change = |id: &str, expected: &str| {
            Some(ModelSelection {
                id: id.into(),
                expected: expected.into(),
            })
        };
        let listed = models.run(None).await.unwrap();
        assert_eq!(listed.selected, "scarab");
        assert_eq!(listed.choices[0].name, "Scarab");
        let saved = models.run(change("sunnypilot:0a", "scarab")).await.unwrap();
        assert_eq!(saved.selected, "sunnypilot:0a");
        for (id, expected, error) in [
            ("k-model", "k-model", Conflict),
            ("unknown", "scarab", InvalidRequest),
            ("", "scarab", InvalidRequest),
            ("two words", "scarab", InvalidRequest),
        ] {
            assert_eq!(models.run(change(id, expected)).await.err(), Some(error));
        }
        write("sunnypilot/models/selection.py", "raise ImportError\n");
        assert_eq!(models.run(None).await.err(), Some(Unavailable));
        fs::remove_dir_all(root).unwrap();
    }
}
