// 本地 SVG 图标集合，名称与界面操作保持对应。

type Props = { name: string; size?: number };

const paths: Record<string, string> = {
  view: 'M3 4h18v16H3z M3 9h18 M8 9v11',
  action: 'm13 2-9 12h7l-1 8 10-13h-7z',
  data: 'M4 5h16v4H4z M4 11h16v4H4z M4 17h16v4H4z',
  settings: 'M4 6h16 M4 12h16 M4 18h16 M8 3v6 M16 9v6 M10 15v6',
  stop: 'M6 6h12v12H6z',
  layers: 'm12 3 10 5-10 5L2 8z M2 12l10 5 10-5 M2 16l10 5 10-5',
  target: 'M12 2v5 M12 17v5 M2 12h5 M17 12h5 M19 12a7 7 0 1 1-14 0 7 7 0 0 1 14 0',
  reset: 'M4 10a8 8 0 1 1 2 8 M4 3v7h7',
  arrow: 'M12 20V4 M5 11l7-7 7 7',
  play: 'm8 4 12 8-12 8z',
  check: 'm5 12 4 4L19 6',
  external: 'M14 3h7v7 M21 3l-12 12 M10 5H4v15h15v-6',
  plus: 'M12 5v14 M5 12h14',
  close: 'M6 6l12 12 M18 6L6 18',
  trash: 'M4 7h16 M9 7V4h6v3 M6 7l1 13h10l1-13 M10 11v6 M14 11v6',
  download: 'M12 4v11 M7 11l5 5 5-5 M5 20h14',
  pause: 'M8 5v14 M16 5v14',
  fit: 'M4 9V4h5 M20 9V4h-5 M4 15v5h5 M20 15v5h-5',
  ruler: 'M3 17 17 3l4 4L7 21z M7 13l2 2 M10 10l2 2 M13 7l2 2',
  follow: 'M12 3v4 M12 17v4 M3 12h4 M17 12h4 M15 12a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
  expand: 'M14 4h6v6 M10 20H4v-6 M20 4l-7 7 M4 20l7-7',
  shrink: 'M20 10h-6V4 M4 14h6v6 M14 10l7-7 M3 21l7-7',
  down: 'm6 9 6 6 6-6',
  up: 'm6 15 6-6 6 6',
  plot: 'M3 20h18 M4 16l5-6 4 3 7-9',
  frames: 'M5 5h5v5H5z M14 14h5v5h-5z M10 7.5h4v7',
  eye: 'M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z M15 12a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
  eyeOff:
    'M3 3l18 18 M10.6 5.1A10 10 0 0 1 12 5c6 0 10 7 10 7a17 17 0 0 1-3 3.6 M6.5 6.6A17 17 0 0 0 2 12s4 7 10 7a9.8 9.8 0 0 0 4.2-.9',
  cube: 'M12 3l8 4.5v9L12 21l-8-4.5v-9z M12 12l8-4.5 M12 12v9 M12 12L4 7.5',
  topdown: 'M4 4h16v16H4z M4 12h16 M12 4v16',
  chart: 'M4 4v16h16 M8 15l3-4 3 2 4-6',
};

// 按名称选取本地 SVG path，未知名称回退到 view，尺寸由 size 指定并继承当前文本颜色。
export default function Icon({ name, size = 19 }: Props) {
  return (
    <svg
      width={size}
      height={size}
      viewBox="0 0 24 24"
      fill="none"
      stroke="currentColor"
      strokeWidth="1.65"
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
    >
      <path d={paths[name] || paths.view} />
    </svg>
  );
}
