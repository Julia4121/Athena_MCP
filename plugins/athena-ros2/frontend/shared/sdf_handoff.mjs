export const DRONE_SDF_GENERATED_MESSAGE = "mission-chat:drone-sdf-generated";
export const ENVIRONMENT_SDF_GENERATED_MESSAGE = "mission-chat:environment-sdf-generated";

export function sdfGenerationUrl(kind, search) {
  const url = `/api/${kind}/generate-sdf`;
  const requestId = new URLSearchParams(search).get("request_id");
  return requestId === null ? url : `${url}?${new URLSearchParams({ request_id: requestId })}`;
}

/** Accept generated paths only from the configurator window this page opened. */
export function generatedSdfPath(event, { origin, source, messageType }) {
  if (!source || event?.origin !== origin || event?.source !== source) return null;
  if (!messageType || event?.data?.type !== messageType) return null;
  if (typeof event.data.path !== "string" || !event.data.path.trim()) return null;
  return event.data.path.trim();
}
