use super::{RequestId, SettingsSource, invalid_json};
use axum::{Extension, Json, extract::rejection::JsonRejection, response::Response};
use carrot_protocol::models::ModelSelection;
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, models::ModelSnapshot};

pub(super) const MODELS: &str = "/api/v1/system/models";

async fn run(id: RequestId, source: SettingsSource, change: Option<ModelSelection>) -> Response {
    #[cfg(target_os = "linux")]
    {
        let result = match source.models.clone() {
            Some(models) if change.is_none() || source.write_models => models.run(change).await,
            _ => Err(carrot_protocol::ErrorCode::Unavailable),
        };
        super::settings::respond(id, result)
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (source, change);
        super::failure(
            id,
            axum::http::StatusCode::SERVICE_UNAVAILABLE,
            carrot_protocol::ErrorCode::Unavailable,
        )
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = MODELS, responses(
    (status = 200, description = "Driving model of this boot and the choices for the next one", body = ModelSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn get_models(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    run(id, source, None).await
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = MODELS, request_body = ModelSelection, responses(
    (status = 200, description = "Choice saved for the next boot", body = ModelSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn select_model(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ModelSelection>, JsonRejection>,
) -> Response {
    match body {
        Ok(Json(change)) => run(id, source, Some(change)).await,
        Err(error) => invalid_json(id, error),
    }
}
