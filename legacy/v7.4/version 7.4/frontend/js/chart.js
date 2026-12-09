// Lightweight canvas charts for the Motor lab (no external library).
//
//   drawTimeChart(canvas, { series, x0, x1, yLabel, xLabel })
//       series: [{ label, color, t: [...seconds], y: [...], dash, width, alpha, axis }]
//       null / NaN values leave a gap. axis: 'left' (default) or 'right' (own scale, e.g. PID output).
//   drawXYChart(canvas, { series, xLabel, yLabel, equal })
//       series: [{ label, color, x: [...], y: [...], alpha }]  - e.g. joint encoder vs motor side
//
// Both scale to the element's CSS size and the screen's pixel ratio on every draw.

const FONT = '11px ui-sans-serif, system-ui, Segoe UI, sans-serif';

function theme() {
    const dark = document.documentElement.classList.contains('dark');
    return {
        text: dark ? '#94a3b8' : '#64748b',
        grid: dark ? 'rgba(148,163,184,0.12)' : 'rgba(15,23,42,0.08)',
        axis: dark ? 'rgba(148,163,184,0.35)' : 'rgba(15,23,42,0.25)',
        legendBg: dark ? 'rgba(2,6,23,0.65)' : 'rgba(255,255,255,0.85)',
    };
}

function prepare(canvas) {
    const ratio = window.devicePixelRatio || 1;
    const width = Math.max(50, canvas.clientWidth);
    const height = Math.max(50, canvas.clientHeight);
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
        canvas.width = Math.round(width * ratio);
        canvas.height = Math.round(height * ratio);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.font = FONT;
    return { ctx, width, height };
}

const finite = v => typeof v === 'number' && Number.isFinite(v);

// "Nice" tick step for a range (1, 2, 5 x 10^n)
export function niceStep(span, count = 5) {
    if (!(span > 0)) return 1;
    const raw = span / count;
    const power = 10 ** Math.floor(Math.log10(raw));
    const unit = raw / power;
    const nice = unit < 1.5 ? 1 : unit < 3.5 ? 2 : unit < 7.5 ? 5 : 10;
    return nice * power;
}

function ticks(min, max, count) {
    const step = niceStep(max - min, count);
    const out = [];
    for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-6; v += step) out.push(Math.abs(v) < step * 1e-9 ? 0 : v);
    return { values: out, step };
}

function label(v, step) {
    const digits = Math.max(0, Math.min(4, -Math.floor(Math.log10(step) + 1e-9)));
    return v.toFixed(digits);
}

function range(values, pad = 0.08) {
    let lo = Infinity;
    let hi = -Infinity;
    for (const v of values) {
        if (!finite(v)) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (lo === Infinity) return [-1, 1];
    if (hi - lo < 1e-9) {
        const m = Math.max(Math.abs(lo) * 0.05, 0.5);
        return [lo - m, hi + m];
    }
    const margin = (hi - lo) * pad;
    return [lo - margin, hi + margin];
}

function legend(ctx, series, x, y, colors) {
    const items = series.filter(s => s.label);
    if (!items.length) return;
    let width = 10;
    items.forEach(s => {
        width += ctx.measureText(s.label).width + 30;
    });
    ctx.fillStyle = colors.legendBg;
    ctx.fillRect(x - width, y, width, 20);
    let cx = x - width + 8;
    items.forEach(s => {
        ctx.strokeStyle = s.color;
        ctx.globalAlpha = s.alpha ?? 1;
        ctx.lineWidth = 2;
        ctx.setLineDash(s.dash || []);
        ctx.beginPath();
        ctx.moveTo(cx, y + 10);
        ctx.lineTo(cx + 16, y + 10);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.globalAlpha = 1;
        ctx.fillStyle = colors.text;
        ctx.fillText(s.label, cx + 20, y + 14);
        cx += ctx.measureText(s.label).width + 30;
    });
}

function message(ctx, width, height, text, colors) {
    ctx.fillStyle = colors.text;
    ctx.textAlign = 'center';
    ctx.fillText(text, width / 2, height / 2);
    ctx.textAlign = 'left';
}

export function drawTimeChart(canvas, { series = [], x0, x1, yLabel = '', xLabel = 's', y2Label = '', emptyText = 'No data yet' }) {
    const { ctx, width, height } = prepare(canvas);
    const colors = theme();
    const right = series.some(s => s.axis === 'right');
    const pad = { l: 54, r: right ? 54 : 14, t: 26, b: 26 };
    const plotW = width - pad.l - pad.r;
    const plotH = height - pad.t - pad.b;
    const hasData = series.some(s => s.y.some(finite));
    if (!hasData || !(x1 > x0)) {
        message(ctx, width, height, emptyText, colors);
        return;
    }
    const visible = s => s.y.filter((v, i) => s.t[i] >= x0 && s.t[i] <= x1);
    const [yl0, yl1] = range(series.filter(s => s.axis !== 'right').flatMap(visible));
    const [yr0, yr1] = right ? range(series.filter(s => s.axis === 'right').flatMap(visible)) : [0, 1];
    const sx = t => pad.l + ((t - x0) / (x1 - x0)) * plotW;
    const syl = v => pad.t + (1 - (v - yl0) / (yl1 - yl0)) * plotH;
    const syr = v => pad.t + (1 - (v - yr0) / (yr1 - yr0)) * plotH;

    // grid + ticks
    ctx.lineWidth = 1;
    const xt = ticks(x0, x1, Math.max(3, Math.floor(plotW / 90)));
    const yt = ticks(yl0, yl1, Math.max(3, Math.floor(plotH / 45)));
    ctx.strokeStyle = colors.grid;
    ctx.fillStyle = colors.text;
    xt.values.forEach(v => {
        const x = sx(v);
        ctx.beginPath();
        ctx.moveTo(x, pad.t);
        ctx.lineTo(x, pad.t + plotH);
        ctx.stroke();
        ctx.textAlign = 'center';
        ctx.fillText(label(v, xt.step), x, height - 8);
    });
    yt.values.forEach(v => {
        const y = syl(v);
        ctx.beginPath();
        ctx.moveTo(pad.l, y);
        ctx.lineTo(pad.l + plotW, y);
        ctx.stroke();
        ctx.textAlign = 'right';
        ctx.fillText(label(v, yt.step), pad.l - 6, y + 4);
    });
    if (right) {
        const rt = ticks(yr0, yr1, Math.max(3, Math.floor(plotH / 45)));
        ctx.textAlign = 'left';
        rt.values.forEach(v => ctx.fillText(label(v, rt.step), pad.l + plotW + 6, syr(v) + 4));
    }
    ctx.textAlign = 'left';
    ctx.fillText(yLabel, 6, 14);
    if (right && y2Label) {
        ctx.textAlign = 'right';
        ctx.fillText(y2Label, width - 6, 14);
        ctx.textAlign = 'left';
    }
    ctx.textAlign = 'right';
    ctx.fillText(xLabel, width - pad.r, height - 8 - 12);
    ctx.textAlign = 'left';
    ctx.strokeStyle = colors.axis;
    ctx.strokeRect(pad.l, pad.t, plotW, plotH);

    // series
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, plotW, plotH);
    ctx.clip();
    series.forEach(s => {
        const sy = s.axis === 'right' ? syr : syl;
        ctx.strokeStyle = s.color;
        ctx.lineWidth = s.width || 1.6;
        ctx.globalAlpha = s.alpha ?? 1;
        ctx.setLineDash(s.dash || []);
        ctx.beginPath();
        let pen = false;
        // Decimate to about 2 points per pixel
        const stride = Math.max(1, Math.floor(s.t.length / (plotW * 2)));
        for (let i = 0; i < s.t.length; i += stride) {
            const t = s.t[i];
            const v = s.y[i];
            if (t < x0 - (x1 - x0) * 0.02 || !finite(v)) {
                pen = false;
                continue;
            }
            const x = sx(t);
            const y = sy(v);
            if (pen) ctx.lineTo(x, y);
            else ctx.moveTo(x, y);
            pen = true;
        }
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.globalAlpha = 1;
    });
    ctx.restore();
    legend(ctx, series, width - pad.r, 3, colors);
}

export function drawXYChart(canvas, { series = [], xLabel = '', yLabel = '', equal = true, emptyText = 'No data yet' }) {
    const { ctx, width, height } = prepare(canvas);
    const colors = theme();
    const pad = { l: 54, r: 14, t: 26, b: 34 };
    const plotW = width - pad.l - pad.r;
    const plotH = height - pad.t - pad.b;
    const xs = series.flatMap(s => s.x.filter((v, i) => finite(v) && finite(s.y[i])));
    if (xs.length < 2) {
        message(ctx, width, height, emptyText, colors);
        return;
    }
    let [x0, x1] = range(xs, 0.06);
    let [y0, y1] = range(series.flatMap(s => s.y.filter((v, i) => finite(v) && finite(s.x[i]))), 0.06);
    if (equal) {
        // same scale on both axes so a 45 degree line means "both encoders agree"
        const span = Math.max(x1 - x0, y1 - y0);
        const cx = (x0 + x1) / 2;
        const cy = (y0 + y1) / 2;
        const ratio = plotW / plotH;
        const spanX = Math.max(span, span * ratio);
        const spanY = spanX / ratio;
        x0 = cx - spanX / 2;
        x1 = cx + spanX / 2;
        y0 = cy - spanY / 2;
        y1 = cy + spanY / 2;
    }
    const sx = v => pad.l + ((v - x0) / (x1 - x0)) * plotW;
    const sy = v => pad.t + (1 - (v - y0) / (y1 - y0)) * plotH;
    ctx.lineWidth = 1;
    ctx.strokeStyle = colors.grid;
    ctx.fillStyle = colors.text;
    const xt = ticks(x0, x1, Math.max(3, Math.floor(plotW / 80)));
    const yt = ticks(y0, y1, Math.max(3, Math.floor(plotH / 45)));
    xt.values.forEach(v => {
        ctx.beginPath();
        ctx.moveTo(sx(v), pad.t);
        ctx.lineTo(sx(v), pad.t + plotH);
        ctx.stroke();
        ctx.textAlign = 'center';
        ctx.fillText(label(v, xt.step), sx(v), height - 18);
    });
    yt.values.forEach(v => {
        ctx.beginPath();
        ctx.moveTo(pad.l, sy(v));
        ctx.lineTo(pad.l + plotW, sy(v));
        ctx.stroke();
        ctx.textAlign = 'right';
        ctx.fillText(label(v, yt.step), pad.l - 6, sy(v) + 4);
    });
    ctx.textAlign = 'center';
    ctx.fillText(xLabel, pad.l + plotW / 2, height - 4);
    ctx.textAlign = 'left';
    ctx.fillText(yLabel, 6, 14);
    ctx.strokeStyle = colors.axis;
    ctx.strokeRect(pad.l, pad.t, plotW, plotH);

    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, plotW, plotH);
    ctx.clip();
    // y = x reference line
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = colors.axis;
    const lo = Math.max(x0, y0);
    const hi = Math.min(x1, y1);
    if (hi > lo) {
        ctx.beginPath();
        ctx.moveTo(sx(lo), sy(lo));
        ctx.lineTo(sx(hi), sy(hi));
        ctx.stroke();
    }
    ctx.setLineDash([]);
    series.forEach(s => {
        ctx.strokeStyle = s.color;
        ctx.globalAlpha = s.alpha ?? 0.9;
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        let pen = false;
        for (let i = 0; i < s.x.length; i++) {
            if (!finite(s.x[i]) || !finite(s.y[i])) {
                pen = false;
                continue;
            }
            if (pen) ctx.lineTo(sx(s.x[i]), sy(s.y[i]));
            else ctx.moveTo(sx(s.x[i]), sy(s.y[i]));
            pen = true;
        }
        ctx.stroke();
        ctx.globalAlpha = 1;
    });
    ctx.restore();
    legend(ctx, series, width - pad.r, 3, colors);
}
