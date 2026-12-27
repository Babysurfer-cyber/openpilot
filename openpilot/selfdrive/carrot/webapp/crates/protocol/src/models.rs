use serde::{Deserialize, Serialize};

/// Printed by the device's own model selection. Unknown fields are ignored on purpose.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelSnapshot {
    /// Name of the model frozen for this boot. This does not attest runtime readiness.
    pub effective_name: String,
    /// Choice ID for the next boot.
    pub selected: String,
    pub pending_name: String,
    pub choices: Vec<ModelChoice>,
    /// Choice ID of a requested download, or empty.
    pub downloading: String,
    pub downloading_name: String,
    /// The chosen model could not start, so this boot runs the fallback model.
    pub failed: bool,
    /// The chosen download was not there at launch, so this boot runs the default model.
    pub sunnypilot_missing: bool,
    /// Required next to the sunnypilot models by their license.
    pub acknowledgment: String,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelChoice {
    pub id: String,
    pub name: String,
    /// Takes navigation inputs.
    pub noo: bool,
    /// On the device. Another choice is downloaded after it is selected.
    pub downloaded: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelSelection {
    pub id: String,
    /// Previously displayed choice ID for the next boot.
    pub expected: String,
}
