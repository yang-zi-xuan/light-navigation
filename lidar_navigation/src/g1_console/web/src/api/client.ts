// 同源 HTTP 客户端；页面身份与访问令牌仅保存在当前页面内存。

// 写请求凭据与只读页面标识分开，刷新后不继承旧控制身份。
let sessionToken = '';
let pageId = '';

export type Session = { session_token: string; owner: string; page_id: string };

export class ApiError extends Error {
  // 保存服务器状态码与错误正文，供重连逻辑区分未授权响应和普通请求失败。
  constructor(
    message: string,
    public status: number,
  ) {
    super(message);
  }
}

// 替换当前页面的 page_id 和写 token，后续 HTTP/WS 请求都使用这次新建的页面身份。
export function activateSession(session: Session) {
  sessionToken = session.session_token;
  pageId = session.page_id;
}

// 按当前页面协议选择 ws/wss，并用非秘密 page_id 选择该页面的遥测流。
export function streamUrl() {
  return (
    (location.protocol === 'https:' ? 'wss://' : 'ws://') +
    location.host +
    '/api/v1/stream?client_id=' +
    encodeURIComponent(pageId) +
    '&demand=explicit'
  );
}
let accessToken = '';

// 将额外访问凭据保存到模块内存，用于后续建立页面会话时的请求头。
export function setAccessToken(value: string) {
  accessToken = value;
}

// 为一次用户操作生成 UUID，服务端和控制节点用它关联回执及去重。
export function requestId() {
  return crypto.randomUUID();
}
// GET 请求附页面身份；POST 再附 JSON 类型和写 token，同源携带 cookie，错误响应转 ApiError。
async function request<T>(path: string, body?: unknown): Promise<T> {
  const headers: Record<string, string> = {};
  if (pageId) headers['X-G1-Page'] = pageId;
  if (body !== undefined) {
    headers['Content-Type'] = 'application/json';
    headers['X-G1-Token'] = sessionToken;
  }
  if (accessToken) headers['X-G1-Access-Token'] = accessToken;
  const response = await fetch('/api/v1' + path, {
    method: body === undefined ? 'GET' : 'POST',
    headers,
    body: body === undefined ? undefined : JSON.stringify(body),
    credentials: 'same-origin',
    signal: AbortSignal.timeout(5000),
  });
  const result = await response.json().catch(() => ({ error: '服务器返回格式错误' }));
  if (!response.ok)
    throw new ApiError(
      result.error || result.message || '请求失败：' + response.status,
      response.status,
    );
  return result as T;
}
// 请求新的页面身份；服务器可复用 cookie 会话，但会为此页面分配新的 owner 和写 token。
export async function connectSession() {
  return request<Session>('/session');
}

// 读取固定 API 路径并保留调用方声明的返回类型。
export const get = <T>(path: string) => request<T>(path);

// 提交一次带 JSON body 的写请求，默认返回请求 ID 与 queued/published 状态。
export const post = <T = { request_id: string; status: string }>(
  path: string,
  body: unknown = {},
) => request<T>(path, body);
