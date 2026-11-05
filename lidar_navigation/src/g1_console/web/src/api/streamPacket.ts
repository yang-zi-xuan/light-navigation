import { Unzlib } from 'fflate';

// 网页地图副本无损解压为有符号单字节，保留未知格 -1，避免展开为数千万 JS number。
function decodeMap(display: any) {
  const message = display.message;
  if (display.type !== 'nav_msgs/msg/OccupancyGrid' || !message?.data_encoding) return;
  const cells = message.info?.width * message.info?.height;
  if (
    message.data_encoding !== 'zlib-int8-base64' ||
    typeof message.data !== 'string' ||
    message.data.length > Math.ceil((8 * 1024 * 1024) / 3) * 4 ||
    !Number.isSafeInteger(message.info?.width) ||
    !Number.isSafeInteger(message.info?.height) ||
    message.info.width <= 0 ||
    message.info.height <= 0 ||
    !Number.isSafeInteger(cells) ||
    cells <= 0 ||
    cells > 36000000
  )
    throw new Error('压缩地图声明非法');
  const packed = Uint8Array.from(atob(message.data), (char) => char.charCodeAt(0));
  const bytes = new Uint8Array(cells);
  let written = 0;
  const decoder = new Unzlib((chunk) => {
    if (chunk.length > cells - written) throw new Error('压缩地图栅格数量不匹配');
    bytes.set(chunk, written);
    written += chunk.length;
  });
  // 限制每次输入，解压器只生成当前小块的输出和32KiB历史窗口。
  // 超长压缩输出在超过声明长度的第一块拒绝，不能通过固定out缓冲被静默截断。
  for (let offset = 0; offset < packed.length; offset += 1024)
    decoder.push(packed.subarray(offset, offset + 1024), offset + 1024 >= packed.length);
  if (written !== cells) throw new Error('压缩地图栅格数量不匹配');
  message.data = new Int8Array(bytes.buffer);
}

// 二进制点云主体直接视为原消息字节，元数据保留 ROS 字段、端序、时间和逐帧 TF。
export function decodeStreamPacket(packet: string | ArrayBuffer) {
  if (typeof packet === 'string') {
    const metadata = JSON.parse(packet);
    for (const display of metadata.kind === 'display_batch' ? metadata.displays : [metadata])
      decodeMap(display);
    return metadata;
  }
  if (packet.byteLength < 8) throw new Error('点云传输封装非法');
  const magic = new DataView(packet).getUint32(0, false);
  if (![0x42505843, 0x42505842].includes(magic)) throw new Error('点云传输封装非法');
  const size = new DataView(packet).getUint32(4, true);
  if (size > packet.byteLength - 8) throw new Error('点云元数据被截断');
  const metadata = JSON.parse(new TextDecoder().decode(new Uint8Array(packet, 8, size)));
  if (magic === 0x42505842) {
    if (
      metadata.kind !== 'display_batch' ||
      !Array.isArray(metadata.displays) ||
      !metadata.displays.length ||
      metadata.displays.length > 64
    )
      throw new Error('点云批次声明非法');
    let offset = 0;
    for (const item of metadata.displays) {
      if (item.kind !== 'display') throw new Error('点云批次包含非法信封');
      decodeMap(item);
      if (item.data_length !== undefined) {
        if (
          item.type !== 'sensor_msgs/msg/PointCloud2' ||
          !item.message ||
          !Number.isSafeInteger(item.data_length) ||
          item.data_length < 0 ||
          item.data_offset !== offset ||
          item.data_length > packet.byteLength - 8 - size - offset
        )
          throw new Error('点云批次字节范围非法');
        item.message.data = new Uint8Array(packet, 8 + size + offset, item.data_length);
        offset += item.data_length;
      }
    }
    if (8 + size + offset !== packet.byteLength) throw new Error('点云批次字节范围非法');
    return metadata;
  }
  if (
    metadata.kind !== 'display' ||
    metadata.type !== 'sensor_msgs/msg/PointCloud2' ||
    !metadata.message
  )
    throw new Error('二进制帧缺少点云声明');
  metadata.message.data = new Uint8Array(packet, 8 + size);
  return metadata;
}
