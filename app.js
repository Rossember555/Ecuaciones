/* ============================================================
   EDO Visualizer — App Engine
   ============================================================ */

// ==================== ODE PARSER ====================
const ODEParser = {
    parse(expr) {
        try {
            const sanitized = expr
                .replace(/\^/g, '**')
                .replace(/sen\b/g, 'Math.sin')
                .replace(/cos\b/g, 'Math.cos')
                .replace(/tan\b/g, 'Math.tan')
                .replace(/sin\b/g, 'Math.sin')
                .replace(/exp\b/g, 'Math.exp')
                .replace(/log\b/g, 'Math.log')
                .replace(/ln\b/g, 'Math.log')
                .replace(/sqrt\b/g, 'Math.sqrt')
                .replace(/abs\b/g, 'Math.abs')
                .replace(/pi\b/g, 'Math.PI')
                .replace(/e\b(?!\w)/g, 'Math.E');
            const fn = new Function('x', 'y', `"use strict"; return (${sanitized});`);
            fn(0, 0); // test
            return fn;
        } catch (e) {
            return null;
        }
    },
    toLatex(expr) {
        return expr
            .replace(/\*/g, '\\cdot ')
            .replace(/x\*\*2|x\^2/g, 'x^2')
            .replace(/y\*\*2|y\^2/g, 'y^2')
            .replace(/sin/g, '\\sin')
            .replace(/cos/g, '\\cos')
            .replace(/tan/g, '\\tan')
            .replace(/exp/g, '\\exp')
            .replace(/log|ln/g, '\\ln')
            .replace(/sqrt/g, '\\sqrt')
            .replace(/pi/g, '\\pi');
    }
};

// ==================== ODE SOLVER (Scalar) ====================
const ODESolver = {
    euler(f, x0, y0, h, steps) {
        const pts = [{ x: x0, y: y0 }];
        let x = x0, y = y0;
        for (let i = 0; i < steps; i++) {
            try {
                const dy = f(x, y);
                if (!isFinite(dy)) break;
                y = y + h * dy;
                x = x + h;
                if (!isFinite(y) || Math.abs(y) > 1e6) break;
                pts.push({ x, y });
            } catch { break; }
        }
        return pts;
    },
    rk4(f, x0, y0, h, steps) {
        const pts = [{ x: x0, y: y0 }];
        let x = x0, y = y0;
        for (let i = 0; i < steps; i++) {
            try {
                const k1 = f(x, y);
                const k2 = f(x + h / 2, y + h * k1 / 2);
                const k3 = f(x + h / 2, y + h * k2 / 2);
                const k4 = f(x + h, y + h * k3);
                if (!isFinite(k1) || !isFinite(k2) || !isFinite(k3) || !isFinite(k4)) break;
                y = y + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
                x = x + h;
                if (!isFinite(y) || Math.abs(y) > 1e6) break;
                pts.push({ x, y });
            } catch { break; }
        }
        return pts;
    },
    solve(f, x0, y0, h, steps, method = 'rk4') {
        const forward = this[method](f, x0, y0, h, steps);
        const backward = this[method](f, x0, y0, -h, steps);
        backward.reverse();
        backward.pop();
        return backward.concat(forward);
    }
};

// ==================== SYSTEM SOLVER (2D) ====================
const SystemSolver = {
    rk4(fx, fy, x0, y0, h, steps) {
        const pts = [{ x: x0, y: y0 }];
        let x = x0, y = y0;
        for (let i = 0; i < steps; i++) {
            try {
                const kx1 = fx(x, y);
                const ky1 = fy(x, y);
                const kx2 = fx(x + h / 2 * kx1, y + h / 2 * ky1);
                const ky2 = fy(x + h / 2 * kx1, y + h / 2 * ky1);
                const kx3 = fx(x + h / 2 * kx2, y + h / 2 * ky2);
                const ky3 = fy(x + h / 2 * kx2, y + h / 2 * ky2);
                const kx4 = fx(x + h * kx3, y + h * ky3);
                const ky4 = fy(x + h * kx3, y + h * ky3);
                if (!isFinite(kx1) || !isFinite(ky1) || !isFinite(kx4) || !isFinite(ky4)) break;
                x = x + (h / 6) * (kx1 + 2 * kx2 + 2 * kx3 + kx4);
                y = y + (h / 6) * (ky1 + 2 * ky2 + 2 * ky3 + ky4);
                if (!isFinite(x) || !isFinite(y) || Math.abs(x) > 1e6 || Math.abs(y) > 1e6) break;
                pts.push({ x, y });
            } catch { break; }
        }
        return pts;
    },
    solve(fx, fy, x0, y0, h, steps) {
        const forward = this.rk4(fx, fy, x0, y0, h, steps);
        const backward = this.rk4(fx, fy, x0, y0, -h, steps);
        backward.reverse();
        backward.pop();
        return backward.concat(forward);
    }
};

// ==================== SLOPE FIELD RENDERER ====================
class SlopeFieldRenderer {
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext('2d');
        this.xMin = -5; this.xMax = 5;
        this.yMin = -5; this.yMax = 5;
        this.density = 20;
        this.segLen = 0.8;
        this.curves = [];
        this.f = null;
        this.showField = true;
        this.resize();
    }

    resize() {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        this.canvas.width = rect.width * dpr;
        this.canvas.height = rect.height * dpr;
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        this.W = rect.width;
        this.H = rect.height;
    }

    toScreen(x, y) {
        return {
            sx: (x - this.xMin) / (this.xMax - this.xMin) * this.W,
            sy: (1 - (y - this.yMin) / (this.yMax - this.yMin)) * this.H
        };
    }

    toWorld(sx, sy) {
        return {
            x: this.xMin + sx / this.W * (this.xMax - this.xMin),
            y: this.yMax - sy / this.H * (this.yMax - this.yMin)
        };
    }

    drawGrid() {
        const ctx = this.ctx;
        ctx.strokeStyle = 'rgba(255,255,255,0.06)';
        ctx.lineWidth = 0.5;
        for (let x = Math.ceil(this.xMin); x <= this.xMax; x++) {
            const { sx } = this.toScreen(x, 0);
            ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, this.H); ctx.stroke();
        }
        for (let y = Math.ceil(this.yMin); y <= this.yMax; y++) {
            const { sy } = this.toScreen(0, y);
            ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(this.W, sy); ctx.stroke();
        }
        // Axes
        ctx.strokeStyle = 'rgba(255,255,255,0.2)';
        ctx.lineWidth = 1.2;
        const { sx: ox, sy: oy } = this.toScreen(0, 0);
        if (ox >= 0 && ox <= this.W) { ctx.beginPath(); ctx.moveTo(ox, 0); ctx.lineTo(ox, this.H); ctx.stroke(); }
        if (oy >= 0 && oy <= this.H) { ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(this.W, oy); ctx.stroke(); }
        // Labels
        ctx.fillStyle = 'rgba(255,255,255,0.35)';
        ctx.font = '11px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        for (let x = Math.ceil(this.xMin); x <= this.xMax; x++) {
            if (x === 0) continue;
            const { sx } = this.toScreen(x, 0);
            ctx.fillText(x, sx, oy + 14 > this.H ? this.H - 4 : Math.max(14, oy + 14));
        }
        ctx.textAlign = 'right';
        for (let y = Math.ceil(this.yMin); y <= this.yMax; y++) {
            if (y === 0) continue;
            const { sy } = this.toScreen(0, y);
            const lx = ox - 6 < 0 ? 20 : ox - 6;
            ctx.fillText(y, lx, sy + 4);
        }
    }

    drawField() {
        if (!this.f || !this.showField) return;
        const ctx = this.ctx;
        const dx = (this.xMax - this.xMin) / this.density;
        const dy = (this.yMax - this.yMin) / this.density;
        const pxLen = this.segLen * this.W / (this.xMax - this.xMin) * dx * 0.4;

        for (let i = 0; i <= this.density; i++) {
            for (let j = 0; j <= this.density; j++) {
                const x = this.xMin + i * dx;
                const y = this.yMin + j * dy;
                let slope;
                try { slope = this.f(x, y); } catch { continue; }
                if (!isFinite(slope)) continue;

                const angle = Math.atan(slope);
                const { sx, sy } = this.toScreen(x, y);
                const ddx = Math.cos(angle) * pxLen;
                const ddy = Math.sin(angle) * pxLen;

                const mag = Math.min(Math.abs(slope), 5) / 5;
                const hue = 85 - mag * 40;
                ctx.strokeStyle = `hsla(${hue}, 90%, 55%, 0.75)`;
                ctx.lineWidth = 1.3;
                ctx.beginPath();
                ctx.moveTo(sx - ddx, sy + ddy);
                ctx.lineTo(sx + ddx, sy - ddy);
                ctx.stroke();

                // Arrow tip
                const tipLen = 3;
                const tipAngle = 0.5;
                ctx.fillStyle = ctx.strokeStyle;
                ctx.beginPath();
                ctx.moveTo(sx + ddx, sy - ddy);
                ctx.lineTo(
                    sx + ddx - Math.cos(angle - tipAngle) * tipLen,
                    sy - ddy + Math.sin(angle - tipAngle) * tipLen
                );
                ctx.lineTo(
                    sx + ddx - Math.cos(angle + tipAngle) * tipLen,
                    sy - ddy + Math.sin(angle + tipAngle) * tipLen
                );
                ctx.fill();
            }
        }
    }

    drawCurves() {
        const ctx = this.ctx;
        const colors = ['#C8FF01', '#FFCE00', '#BBD55B', '#FF7900', '#00A4B5', '#7223B7', '#63783A', '#34d399'];
        this.curves.forEach((pts, idx) => {
            if (pts.length < 2) return;
            ctx.strokeStyle = colors[idx % colors.length];
            ctx.lineWidth = 2.5;
            ctx.shadowColor = colors[idx % colors.length];
            ctx.shadowBlur = 8;
            ctx.beginPath();
            const start = this.toScreen(pts[0].x, pts[0].y);
            ctx.moveTo(start.sx, start.sy);
            for (let i = 1; i < pts.length; i++) {
                const p = this.toScreen(pts[i].x, pts[i].y);
                ctx.lineTo(p.sx, p.sy);
            }
            ctx.stroke();
            ctx.shadowBlur = 0;
        });

        // Draw IC dots on top
        this.curves.forEach((pts, idx) => {
            if (pts.length < 2) return;
            ctx.fillStyle = colors[idx % colors.length];
            const ic = pts[Math.floor(pts.length / 2)];
            const { sx, sy } = this.toScreen(ic.x, ic.y);
            ctx.beginPath();
            ctx.arc(sx, sy, 5, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = '#fff';
            ctx.lineWidth = 1.5;
            ctx.stroke();
        });
    }

    render() {
        this.ctx.clearRect(0, 0, this.W, this.H);
        this.drawGrid();
        this.drawField();
        this.drawCurves();
    }

    clearCurves() {
        this.curves = [];
        this.render();
    }
}

// ==================== VECTOR FIELD RENDERER (Systems) ====================
class VectorFieldRenderer {
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext('2d');
        this.xMin = -5; this.xMax = 5;
        this.yMin = -5; this.yMax = 5;
        this.density = 16;
        this.fx = null;
        this.fy = null;
        this.trajectories = [];
        this.resize();
    }

    resize() {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        this.canvas.width = rect.width * dpr;
        this.canvas.height = rect.height * dpr;
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        this.W = rect.width;
        this.H = rect.height;
    }

    toScreen(x, y) {
        return {
            sx: (x - this.xMin) / (this.xMax - this.xMin) * this.W,
            sy: (1 - (y - this.yMin) / (this.yMax - this.yMin)) * this.H
        };
    }

    toWorld(sx, sy) {
        return {
            x: this.xMin + sx / this.W * (this.xMax - this.xMin),
            y: this.yMax - sy / this.H * (this.yMax - this.yMin)
        };
    }

    drawGrid() {
        const ctx = this.ctx;
        ctx.strokeStyle = 'rgba(255,255,255,0.06)';
        ctx.lineWidth = 0.5;
        for (let x = Math.ceil(this.xMin); x <= this.xMax; x++) {
            const { sx } = this.toScreen(x, 0);
            ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, this.H); ctx.stroke();
        }
        for (let y = Math.ceil(this.yMin); y <= this.yMax; y++) {
            const { sy } = this.toScreen(0, y);
            ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(this.W, sy); ctx.stroke();
        }
        // Axes
        ctx.strokeStyle = 'rgba(255,255,255,0.25)';
        ctx.lineWidth = 1.5;
        const { sx: ox, sy: oy } = this.toScreen(0, 0);
        if (ox >= 0 && ox <= this.W) { ctx.beginPath(); ctx.moveTo(ox, 0); ctx.lineTo(ox, this.H); ctx.stroke(); }
        if (oy >= 0 && oy <= this.H) { ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(this.W, oy); ctx.stroke(); }
        // Axis labels
        ctx.fillStyle = 'rgba(255,255,255,0.35)';
        ctx.font = '11px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        for (let x = Math.ceil(this.xMin); x <= this.xMax; x++) {
            if (x === 0) continue;
            const { sx } = this.toScreen(x, 0);
            ctx.fillText(x, sx, oy + 14 > this.H ? this.H - 4 : Math.max(14, oy + 14));
        }
        ctx.textAlign = 'right';
        for (let y = Math.ceil(this.yMin); y <= this.yMax; y++) {
            if (y === 0) continue;
            const { sy } = this.toScreen(0, y);
            const lx = ox - 6 < 0 ? 20 : ox - 6;
            ctx.fillText(y, lx, sy + 4);
        }
        // Axis names
        ctx.fillStyle = 'rgba(200,255,1,0.6)';
        ctx.font = 'bold 13px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('x', this.W - 12, oy + 16 > this.H ? this.H - 6 : Math.max(16, oy + 16));
        ctx.fillText('y', ox - 10 < 0 ? 14 : ox - 10, 14);
    }

    drawVectorField() {
        if (!this.fx || !this.fy) return;
        const ctx = this.ctx;
        const dx = (this.xMax - this.xMin) / this.density;
        const dy = (this.yMax - this.yMin) / this.density;
        const maxPxLen = Math.min(this.W, this.H) / this.density * 0.42;

        // First pass: find max magnitude for normalization
        let maxMag = 0;
        for (let i = 0; i <= this.density; i++) {
            for (let j = 0; j <= this.density; j++) {
                const x = this.xMin + i * dx;
                const y = this.yMin + j * dy;
                try {
                    const vx = this.fx(x, y);
                    const vy = this.fy(x, y);
                    if (isFinite(vx) && isFinite(vy)) {
                        maxMag = Math.max(maxMag, Math.sqrt(vx * vx + vy * vy));
                    }
                } catch { }
            }
        }
        if (maxMag === 0) maxMag = 1;

        // Second pass: draw arrows
        for (let i = 0; i <= this.density; i++) {
            for (let j = 0; j <= this.density; j++) {
                const x = this.xMin + i * dx;
                const y = this.yMin + j * dy;
                let vx, vy;
                try {
                    vx = this.fx(x, y);
                    vy = this.fy(x, y);
                } catch { continue; }
                if (!isFinite(vx) || !isFinite(vy)) continue;

                const mag = Math.sqrt(vx * vx + vy * vy);
                if (mag < 1e-10) continue;

                const { sx, sy } = this.toScreen(x, y);

                // Normalize and scale
                const scale = Math.min(mag / maxMag, 1);
                const len = maxPxLen * (0.3 + 0.7 * scale);
                const angle = Math.atan2(-vy, vx); // negative vy because screen y is flipped

                const ex = sx + Math.cos(angle) * len;
                const ey = sy + Math.sin(angle) * len;

                // Color by magnitude: green (low) → gold (mid) → orange (high)
                const t = Math.min(mag / maxMag, 1);
                const hue = 85 - t * 55; // 85 (green) → 30 (orange)
                const lightness = 55 + t * 10;
                ctx.strokeStyle = `hsla(${hue}, 90%, ${lightness}%, 0.8)`;
                ctx.fillStyle = ctx.strokeStyle;
                ctx.lineWidth = 1.4;

                // Draw line
                ctx.beginPath();
                ctx.moveTo(sx, sy);
                ctx.lineTo(ex, ey);
                ctx.stroke();

                // Arrowhead
                const headLen = Math.max(4, len * 0.3);
                const headAngle = 0.45;
                ctx.beginPath();
                ctx.moveTo(ex, ey);
                ctx.lineTo(
                    ex - Math.cos(angle - headAngle) * headLen,
                    ey - Math.sin(angle - headAngle) * headLen
                );
                ctx.lineTo(
                    ex - Math.cos(angle + headAngle) * headLen,
                    ey - Math.sin(angle + headAngle) * headLen
                );
                ctx.closePath();
                ctx.fill();
            }
        }
    }

    drawTrajectories() {
        const ctx = this.ctx;
        const colors = ['#C8FF01', '#FFCE00', '#FF7900', '#00A4B5', '#7223B7', '#BBD55B', '#63783A', '#34d399'];
        this.trajectories.forEach((pts, idx) => {
            if (pts.length < 2) return;
            const color = colors[idx % colors.length];
            ctx.strokeStyle = color;
            ctx.lineWidth = 2.5;
            ctx.shadowColor = color;
            ctx.shadowBlur = 6;
            ctx.beginPath();
            const start = this.toScreen(pts[0].x, pts[0].y);
            ctx.moveTo(start.sx, start.sy);
            for (let i = 1; i < pts.length; i++) {
                const p = this.toScreen(pts[i].x, pts[i].y);
                ctx.lineTo(p.sx, p.sy);
            }
            ctx.stroke();
            ctx.shadowBlur = 0;

            // Direction arrows along trajectory
            const arrowInterval = Math.max(1, Math.floor(pts.length / 8));
            for (let i = arrowInterval; i < pts.length - 1; i += arrowInterval) {
                const p0 = this.toScreen(pts[i].x, pts[i].y);
                const p1 = this.toScreen(pts[i + 1].x, pts[i + 1].y);
                const dx = p1.sx - p0.sx;
                const dy = p1.sy - p0.sy;
                const len = Math.sqrt(dx * dx + dy * dy);
                if (len < 2) continue;
                const angle = Math.atan2(dy, dx);
                const hl = 5;
                ctx.fillStyle = color;
                ctx.beginPath();
                ctx.moveTo(p0.sx, p0.sy);
                ctx.lineTo(p0.sx - Math.cos(angle - 0.5) * hl, p0.sy - Math.sin(angle - 0.5) * hl);
                ctx.lineTo(p0.sx - Math.cos(angle + 0.5) * hl, p0.sy - Math.sin(angle + 0.5) * hl);
                ctx.closePath();
                ctx.fill();
            }
        });

        // Draw starting points
        this.trajectories.forEach((pts, idx) => {
            if (pts.length < 2) return;
            const color = colors[idx % colors.length];
            const ic = pts[Math.floor(pts.length / 2)];
            const { sx, sy } = this.toScreen(ic.x, ic.y);
            ctx.fillStyle = color;
            ctx.beginPath();
            ctx.arc(sx, sy, 6, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = '#fff';
            ctx.lineWidth = 2;
            ctx.stroke();
        });
    }

    render() {
        this.ctx.clearRect(0, 0, this.W, this.H);
        this.drawGrid();
        this.drawVectorField();
        this.drawTrajectories();
    }

    clearTrajectories() {
        this.trajectories = [];
        this.render();
    }
}

// ==================== GALLERY DATA ====================
const GALLERY = [
    { name: 'Lineal Simple', expr: 'x + y', desc: 'Crecimiento combinado de x e y. Las soluciones divergen exponencialmente.', tag: 'Lineal', solution: 'y = Ce^x − x − 1' },
    { name: 'Cuadrática', expr: 'x*x - y', desc: 'La parábola x² actúa como atractor. Las soluciones convergen hacia y = x² − 2x + 2.', tag: 'No Lineal', solution: 'y → x² − 2x + 2' },
    { name: 'Separable Trigonométrica', expr: 'sin(x)*cos(y)', desc: 'Comportamiento periódico mixto. Las curvas oscilan siguiendo los nodos trigonométricos.', tag: 'Separable', solution: 'Separable: ∫sec(y)dy = −cos(x)+C' },
    { name: 'Ecuación Logística', expr: 'y*(1-y)', desc: 'Modelo de crecimiento poblacional. Equilibrios en y=0 (inestable) e y=1 (estable).', tag: 'Autónoma', solution: 'y = 1/(1+Ce^{−x})' },
    { name: 'Homogénea', expr: '-y/x', desc: 'Rectas que pasan por el origen. Las soluciones son hipérbolas xy = C.', tag: 'Homogénea', solution: 'y = C/x' },
    { name: 'Crecimiento Exponencial', expr: 'x*y', desc: 'Crecimiento modulado por x. El signo de x determina si las soluciones crecen o decrecen.', tag: 'Separable', solution: 'y = Ce^{x²/2}' },
    { name: 'Tipo Riccati', expr: 'y*y - x', desc: 'Ecuación no lineal que exhibe singularidades. Soluciones que explotan en tiempo finito.', tag: 'No Lineal', solution: 'Ecuación de Riccati' },
    { name: 'Circunferencias', expr: '-x/y', desc: 'Las curvas solución son circunferencias centradas en el origen: x² + y² = C.', tag: 'Exacta', solution: 'x² + y² = C²' },
    { name: 'Oscilador Amortiguado', expr: '-0.5*y - sin(x)', desc: 'Combina amortiguamiento con fuerza restauradora sinusoidal. Similar a un péndulo amortiguado.', tag: 'Física', solution: 'Numérica' },
    { name: 'Campo Espiral', expr: 'y + x*0.3', desc: 'Genera trayectorias espirales que se alejan del origen por la componente lineal en x.', tag: 'Lineal', solution: 'y = Ce^x − 0.3x − 0.3' },
];

// ==================== ANIMATED CURVE DRAWER ====================
class AnimatedCurveDrawer {
    constructor(renderer, arrayName = 'curves') {
        this.renderer = renderer;
        this.arrayName = arrayName;
        this.queue = [];
        this.animating = false;
    }

    addCurve(pts, animate = true) {
        if (!animate) {
            this.renderer[this.arrayName].push(pts);
            this.renderer.render();
            return;
        }
        this.queue.push(pts);
        if (!this.animating) this._animate();
    }

    _animate() {
        if (this.queue.length === 0) { this.animating = false; return; }
        this.animating = true;
        const pts = this.queue.shift();
        const partial = [];
        this.renderer[this.arrayName].push(partial);
        let i = 0;
        const step = () => {
            const batch = Math.max(3, Math.floor(pts.length / 80));
            for (let b = 0; b < batch && i < pts.length; b++, i++) {
                partial.push(pts[i]);
            }
            this.renderer.render();
            if (i < pts.length) {
                requestAnimationFrame(step);
            } else {
                this._animate();
            }
        };
        requestAnimationFrame(step);
    }
}

// ==================== APP CONTROLLER ====================
document.addEventListener('DOMContentLoaded', () => {
    // ---- Tab navigation ----
    const tabs = document.querySelectorAll('.nav-tab');
    const contents = document.querySelectorAll('.tab-content');
    tabs.forEach(tab => {
        tab.addEventListener('click', () => {
            tabs.forEach(t => t.classList.remove('active'));
            contents.forEach(c => c.classList.remove('active'));
            tab.classList.add('active');
            document.getElementById('tab-' + tab.dataset.tab).classList.add('active');
            if (tab.dataset.tab === 'campo') { campoRenderer.resize(); campoRenderer.render(); }
            if (tab.dataset.tab === 'sistemas') { sysRenderer.resize(); sysRenderer.render(); }
            if (tab.dataset.tab === 'teoria' && window.MathJax) MathJax.typeset();
        });
    });

    // =============================================
    // ---- EDO ESCALAR (Unified tab) ----
    // =============================================
    const canvasCampo = document.getElementById('canvas-campo');
    const campoRenderer = new SlopeFieldRenderer(canvasCampo);
    const campoAnimator = new AnimatedCurveDrawer(campoRenderer, 'curves');

    function updateCampo() {
        const expr = document.getElementById('eq-input-campo').value;
        const f = ODEParser.parse(expr);
        if (!f) return;
        campoRenderer.f = f;
        campoRenderer.density = parseInt(document.getElementById('density-slider').value);
        campoRenderer.segLen = parseInt(document.getElementById('seg-len-slider').value) / 10;
        campoRenderer.xMin = parseFloat(document.getElementById('xmin-campo').value);
        campoRenderer.xMax = parseFloat(document.getElementById('xmax-campo').value);
        campoRenderer.yMin = parseFloat(document.getElementById('ymin-campo').value);
        campoRenderer.yMax = parseFloat(document.getElementById('ymax-campo').value);
        const preview = document.getElementById('eq-preview-campo');
        preview.innerHTML = `\\(\\frac{dy}{dx} = ${ODEParser.toLatex(expr)}\\)`;
        if (window.MathJax) MathJax.typeset([preview]);
        campoRenderer.resize();
        campoRenderer.render();
    }

    document.getElementById('btn-draw-field').addEventListener('click', updateCampo);
    document.getElementById('btn-clear-curves').addEventListener('click', () => {
        campoRenderer.curves = [];
        campoRenderer.render();
    });
    document.getElementById('preset-campo').addEventListener('change', e => {
        document.getElementById('eq-input-campo').value = e.target.value;
        campoRenderer.curves = [];
        updateCampo();
    });
    document.getElementById('density-slider').addEventListener('input', e => {
        document.getElementById('density-val').textContent = e.target.value;
        updateCampo();
    });
    document.getElementById('seg-len-slider').addEventListener('input', e => {
        document.getElementById('seg-len-val').textContent = (parseInt(e.target.value) / 10).toFixed(1);
        updateCampo();
    });

    // Show/hide field toggle
    document.getElementById('show-field-toggle').addEventListener('change', e => {
        campoRenderer.showField = e.target.checked;
        campoRenderer.render();
    });

    // Step slider
    document.getElementById('step-slider').addEventListener('input', e => {
        document.getElementById('step-val').textContent = (parseInt(e.target.value) / 100).toFixed(2);
    });

    // Initial conditions management
    document.getElementById('btn-add-ic').addEventListener('click', () => {
        const list = document.getElementById('ic-list');
        const row = document.createElement('div');
        row.className = 'ic-row';
        row.innerHTML = `
      <input type="number" class="ic-x" value="0" step="0.5">
      <input type="number" class="ic-y" value="${(Math.random() * 4 - 2).toFixed(1)}" step="0.5">
      <button class="btn-remove-ic" title="Eliminar">✕</button>`;
        row.querySelector('.btn-remove-ic').addEventListener('click', () => row.remove());
        list.appendChild(row);
    });

    document.querySelectorAll('.btn-remove-ic').forEach(btn => {
        btn.addEventListener('click', () => btn.parentElement.remove());
    });

    // Solve button — resolves all ICs
    document.getElementById('btn-solve').addEventListener('click', () => {
        const expr = document.getElementById('eq-input-campo').value;
        const f = ODEParser.parse(expr);
        if (!f) return;
        campoRenderer.f = f;
        campoRenderer.curves = [];
        updateCampo();

        const method = document.getElementById('method-select').value;
        const h = parseInt(document.getElementById('step-slider').value) / 100;
        const animate = document.getElementById('animate-toggle').checked;
        const steps = Math.floor(10 / h);

        const rows = document.querySelectorAll('#ic-list .ic-row');
        rows.forEach(row => {
            const x0 = parseFloat(row.querySelector('.ic-x').value);
            const y0 = parseFloat(row.querySelector('.ic-y').value);
            const pts = ODESolver.solve(f, x0, y0, h, steps, method);
            campoAnimator.addCurve(pts, animate);
        });
    });

    // Click on campo canvas to add solution curve
    canvasCampo.addEventListener('click', e => {
        const rect = canvasCampo.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        const { x, y } = campoRenderer.toWorld(sx, sy);
        if (!campoRenderer.f) updateCampo();
        if (campoRenderer.f) {
            const method = document.getElementById('method-select').value;
            const h = parseInt(document.getElementById('step-slider').value) / 100;
            const animate = document.getElementById('animate-toggle').checked;
            const pts = ODESolver.solve(campoRenderer.f, x, y, h, Math.floor(10 / h), method);
            campoAnimator.addCurve(pts, animate);
        }
    });

    canvasCampo.addEventListener('mousemove', e => {
        const rect = canvasCampo.getBoundingClientRect();
        const { x, y } = campoRenderer.toWorld(e.clientX - rect.left, e.clientY - rect.top);
        document.getElementById('coords-campo').textContent = `x: ${x.toFixed(2)}, y: ${y.toFixed(2)}`;
    });

    // =============================================
    // ---- SISTEMAS DE EDOs ----
    // =============================================
    const canvasSys = document.getElementById('canvas-sistemas');
    const sysRenderer = new VectorFieldRenderer(canvasSys);
    const sysAnimator = new AnimatedCurveDrawer(sysRenderer, 'trajectories');

    function updateSystem() {
        const dxExpr = document.getElementById('sys-eq-dx').value;
        const dyExpr = document.getElementById('sys-eq-dy').value;
        const fx = ODEParser.parse(dxExpr);
        const fy = ODEParser.parse(dyExpr);
        if (!fx || !fy) return;
        sysRenderer.fx = fx;
        sysRenderer.fy = fy;
        sysRenderer.density = parseInt(document.getElementById('sys-density-slider').value);
        sysRenderer.xMin = parseFloat(document.getElementById('xmin-sys').value);
        sysRenderer.xMax = parseFloat(document.getElementById('xmax-sys').value);
        sysRenderer.yMin = parseFloat(document.getElementById('ymin-sys').value);
        sysRenderer.yMax = parseFloat(document.getElementById('ymax-sys').value);

        const preview = document.getElementById('sys-eq-preview');
        preview.innerHTML = `\\(\\frac{dx}{dt} = ${ODEParser.toLatex(dxExpr)}\\)<br>\\(\\frac{dy}{dt} = ${ODEParser.toLatex(dyExpr)}\\)`;
        if (window.MathJax) MathJax.typeset([preview]);

        sysRenderer.resize();
        sysRenderer.render();
    }

    document.getElementById('btn-draw-system').addEventListener('click', updateSystem);
    document.getElementById('btn-clear-system').addEventListener('click', () => sysRenderer.clearTrajectories());

    document.getElementById('preset-sistema').addEventListener('change', e => {
        const parts = e.target.value.split('|');
        document.getElementById('sys-eq-dx').value = parts[0];
        document.getElementById('sys-eq-dy').value = parts[1];
        sysRenderer.trajectories = [];
        updateSystem();
    });

    document.getElementById('sys-density-slider').addEventListener('input', e => {
        document.getElementById('sys-density-val').textContent = e.target.value;
        updateSystem();
    });

    // Click on system canvas to add trajectory
    canvasSys.addEventListener('click', e => {
        const rect = canvasSys.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        const { x, y } = sysRenderer.toWorld(sx, sy);
        if (!sysRenderer.fx || !sysRenderer.fy) updateSystem();
        if (sysRenderer.fx && sysRenderer.fy) {
            const pts = SystemSolver.solve(sysRenderer.fx, sysRenderer.fy, x, y, 0.02, 800);
            sysAnimator.addCurve(pts, true);
        }
    });

    canvasSys.addEventListener('mousemove', e => {
        const rect = canvasSys.getBoundingClientRect();
        const { x, y } = sysRenderer.toWorld(e.clientX - rect.left, e.clientY - rect.top);
        document.getElementById('coords-sistemas').textContent = `x: ${x.toFixed(2)}, y: ${y.toFixed(2)}`;
    });

    // =============================================
    // ---- GALLERY ----
    // =============================================
    function buildGallery() {
        const grid = document.getElementById('gallery-grid');
        grid.innerHTML = '';
        GALLERY.forEach((item, idx) => {
            const card = document.createElement('div');
            card.className = 'gallery-card';
            card.innerHTML = `
        <div class="gallery-canvas-wrap"><canvas id="gallery-cv-${idx}"></canvas></div>
        <div class="gallery-info">
          <h4>${item.name}</h4>
          <div class="gallery-eq">dy/dx = ${item.expr}</div>
          <p>${item.desc}</p>
          <p style="margin-top:6px;color:#FFCE00;font-family:var(--font-mono);font-size:0.8rem;">${item.solution}</p>
          <span class="gallery-tag">${item.tag}</span>
        </div>`;
            grid.appendChild(card);

            // Click to load in EDO Escalar tab
            card.addEventListener('click', () => {
                document.getElementById('eq-input-campo').value = item.expr;
                tabs.forEach(t => t.classList.remove('active'));
                contents.forEach(c => c.classList.remove('active'));
                tabs[2].classList.add('active');
                document.getElementById('tab-campo').classList.add('active');
                campoRenderer.curves = [];
                updateCampo();
            });

            // Draw mini slope field
            requestAnimationFrame(() => {
                const cv = document.getElementById(`gallery-cv-${idx}`);
                if (!cv) return;
                const r = new SlopeFieldRenderer(cv);
                r.density = 14;
                r.segLen = 0.7;
                const f = ODEParser.parse(item.expr);
                if (f) {
                    r.f = f;
                    const ics = [
                        { x: 0, y: 1 }, { x: 0, y: -1 }, { x: -2, y: 0 }, { x: 1, y: 2 }, { x: -1, y: -2 }
                    ];
                    ics.forEach(ic => {
                        try {
                            const pts = ODESolver.solve(f, ic.x, ic.y, 0.03, 300, 'rk4');
                            r.curves.push(pts);
                        } catch { }
                    });
                    r.render();
                }
            });
        });
    }

    // ---- RESIZE ----
    let resizeTimer;
    window.addEventListener('resize', () => {
        clearTimeout(resizeTimer);
        resizeTimer = setTimeout(() => {
            campoRenderer.resize(); campoRenderer.render();
            sysRenderer.resize(); sysRenderer.render();
        }, 150);
    });

    // =============================================
    // ---- APLICACIONES (Physics / Engineering) ----
    // =============================================
    const APPLICATIONS = [
        {
            id: 'newton-cooling',
            icon: '🌡️',
            name: 'Enfriamiento de Newton',
            tag: 'Termodinámica',
            desc: 'Un cuerpo caliente se enfría en un ambiente. La tasa de cambio de temperatura es proporcional a la diferencia con la temperatura ambiente.',
            equation: '\\frac{dT}{dt} = -k(T - T_{amb})',
            params: [
                { id: 'T0', label: 'T₀ (°C)', min: 50, max: 200, value: 90, step: 5 },
                { id: 'Tamb', label: 'T_amb (°C)', min: 10, max: 40, value: 22, step: 1 },
                { id: 'k', label: 'k (coef.)', min: 1, max: 20, value: 5, step: 1, divisor: 100 },
                { id: 'tmax', label: 't_max (min)', min: 5, max: 60, value: 30, step: 5 }
            ],
            solve(p) {
                const T0 = p.T0, Tamb = p.Tamb, k = p.k, tmax = p.tmax;
                const h = 0.05;
                const pts = [];
                let T = T0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t, y: T });
                    T += h * (-k * (T - Tamb));
                }
                return { pts, xLabel: 'Tiempo (min)', yLabel: 'T (°C)' };
            },
            scalarExpr: p => `-(${p.k})*(y - ${p.Tamb})`
        },
        {
            id: 'rc-circuit',
            icon: '⚡',
            name: 'Circuito RC',
            tag: 'Ing. Eléctrica',
            desc: 'Carga de un condensador a través de una resistencia. El voltaje crece exponencialmente hasta alcanzar el voltaje de la fuente.',
            equation: '\\frac{dV_C}{dt} = \\frac{V_s - V_C}{RC}',
            params: [
                { id: 'Vs', label: 'Vs (V)', min: 1, max: 24, value: 12, step: 1 },
                { id: 'R', label: 'R (kΩ)', min: 1, max: 100, value: 10, step: 1 },
                { id: 'C', label: 'C (μF)', min: 1, max: 1000, value: 100, step: 10 },
                { id: 'V0', label: 'V₀ (V)', min: 0, max: 24, value: 0, step: 1 }
            ],
            solve(p) {
                const Vs = p.Vs, R = p.R * 1000, C = p.C / 1e6, V0 = p.V0;
                const tau = R * C;
                const tmax = tau * 6;
                const h = tmax / 600;
                const pts = [];
                let V = V0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t * 1000, y: V }); // t in ms
                    V += h * ((Vs - V) / (R * C));
                }
                return { pts, xLabel: 'Tiempo (ms)', yLabel: 'V_C (V)' };
            },
            scalarExpr: p => `(${p.Vs} - y) / (${p.R * 1000} * ${p.C / 1e6})`
        },
        {
            id: 'free-fall',
            icon: '🪂',
            name: 'Caída Libre con Resistencia',
            tag: 'Mecánica',
            desc: 'Un objeto cae bajo gravedad con fricción del aire proporcional a la velocidad. Alcanza una velocidad terminal.',
            equation: '\\frac{dv}{dt} = g - \\frac{b}{m}v',
            params: [
                { id: 'g', label: 'g (m/s²)', min: 1, max: 20, value: 9.8, step: 0.1 },
                { id: 'm', label: 'm (kg)', min: 1, max: 100, value: 10, step: 1 },
                { id: 'b', label: 'b (coef. arrastre)', min: 1, max: 50, value: 5, step: 1, divisor: 10 },
                { id: 'v0', label: 'v₀ (m/s)', min: 0, max: 50, value: 0, step: 1 }
            ],
            solve(p) {
                const g = p.g, m = p.m, b = p.b, v0 = p.v0;
                const tmax = 20;
                const h = 0.02;
                const pts = [];
                let v = v0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t, y: v });
                    v += h * (g - (b / m) * v);
                }
                return { pts, xLabel: 'Tiempo (s)', yLabel: 'v (m/s)' };
            },
            scalarExpr: p => `${p.g} - (${p.b}/${p.m})*y`
        },
        {
            id: 'radioactive',
            icon: '☢️',
            name: 'Decaimiento Radiactivo',
            tag: 'Física Nuclear',
            desc: 'La cantidad de material radiactivo decrece exponencialmente con tasa proporcional a la cantidad presente.',
            equation: '\\frac{dN}{dt} = -\\lambda N',
            params: [
                { id: 'N0', label: 'N₀ (átomos)', min: 100, max: 10000, value: 1000, step: 100 },
                { id: 'lambda', label: 'λ (1/s)', min: 1, max: 50, value: 10, step: 1, divisor: 100 },
                { id: 'tmax', label: 't_max (s)', min: 10, max: 200, value: 50, step: 10 }
            ],
            solve(p) {
                const N0 = p.N0, lambda = p.lambda, tmax = p.tmax;
                const h = tmax / 600;
                const pts = [];
                let N = N0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t, y: N });
                    N += h * (-lambda * N);
                }
                return { pts, xLabel: 'Tiempo (s)', yLabel: 'N (átomos)' };
            },
            scalarExpr: p => `-(${p.lambda})*y`
        },
        {
            id: 'logistic',
            icon: '🌱',
            name: 'Crecimiento Poblacional',
            tag: 'Biología',
            desc: 'La población crece con tasa proporcional a su tamaño pero limitada por la capacidad de carga del ambiente.',
            equation: '\\frac{dP}{dt} = rP\\left(1 - \\frac{P}{K}\\right)',
            params: [
                { id: 'P0', label: 'P₀ (individuos)', min: 10, max: 500, value: 50, step: 10 },
                { id: 'r', label: 'r (tasa)', min: 1, max: 30, value: 10, step: 1, divisor: 100 },
                { id: 'K', label: 'K (capacidad)', min: 100, max: 5000, value: 1000, step: 100 },
                { id: 'tmax', label: 't_max', min: 20, max: 200, value: 80, step: 10 }
            ],
            solve(p) {
                const P0 = p.P0, r = p.r, K = p.K, tmax = p.tmax;
                const h = tmax / 600;
                const pts = [];
                let P = P0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t, y: P });
                    P += h * (r * P * (1 - P / K));
                }
                return { pts, xLabel: 'Tiempo', yLabel: 'Población' };
            },
            scalarExpr: p => `(${p.r})*y*(1 - y/${p.K})`
        },
        {
            id: 'mixing-tank',
            icon: '🧪',
            name: 'Tanque de Mezcla',
            tag: 'Ing. Química',
            desc: 'Un tanque recibe una solución con concentración constante y drena al mismo caudal. La concentración evoluciona hacia el equilibrio.',
            equation: '\\frac{dC}{dt} = \\frac{Q}{V}(C_{in} - C)',
            params: [
                { id: 'Cin', label: 'C_in (g/L)', min: 1, max: 50, value: 20, step: 1 },
                { id: 'C0', label: 'C₀ (g/L)', min: 0, max: 50, value: 2, step: 1 },
                { id: 'Q', label: 'Q (L/min)', min: 1, max: 20, value: 5, step: 1 },
                { id: 'V', label: 'V (L)', min: 10, max: 500, value: 100, step: 10 }
            ],
            solve(p) {
                const Cin = p.Cin, C0 = p.C0, Q = p.Q, V = p.V;
                const tau = V / Q;
                const tmax = tau * 5;
                const h = tmax / 600;
                const pts = [];
                let C = C0;
                for (let t = 0; t <= tmax; t += h) {
                    pts.push({ x: t, y: C });
                    C += h * ((Q / V) * (Cin - C));
                }
                return { pts, xLabel: 'Tiempo (min)', yLabel: 'C (g/L)' };
            },
            scalarExpr: p => `(${p.Q}/${p.V})*(${p.Cin} - y)`
        }
    ];

    function drawAppCanvas(canvas, result) {
        const ctx = canvas.getContext('2d');
        const dpr = window.devicePixelRatio || 1;
        const rect = canvas.parentElement ? canvas.getBoundingClientRect() : { width: canvas.width, height: canvas.height };
        canvas.width = rect.width * dpr;
        canvas.height = rect.height * dpr;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        const W = rect.width, H = rect.height;
        const { pts, xLabel, yLabel } = result;
        if (!pts || pts.length < 2) return;

        const pad = { left: 55, right: 20, top: 20, bottom: 36 };
        const pw = W - pad.left - pad.right;
        const ph = H - pad.top - pad.bottom;

        let xMin = pts[0].x, xMax = pts[pts.length - 1].x;
        let yMin = Infinity, yMax = -Infinity;
        pts.forEach(p => { if (p.y < yMin) yMin = p.y; if (p.y > yMax) yMax = p.y; });
        const yPad = (yMax - yMin) * 0.08 || 1;
        yMin -= yPad; yMax += yPad;

        function toSx(x) { return pad.left + (x - xMin) / (xMax - xMin) * pw; }
        function toSy(y) { return pad.top + (1 - (y - yMin) / (yMax - yMin)) * ph; }

        // Background
        ctx.fillStyle = 'rgba(15, 26, 6, 0.9)';
        ctx.fillRect(0, 0, W, H);

        // Grid lines
        ctx.strokeStyle = 'rgba(255,255,255,0.06)';
        ctx.lineWidth = 0.5;
        const xTicks = 6, yTicks = 5;
        for (let i = 0; i <= xTicks; i++) {
            const x = xMin + i * (xMax - xMin) / xTicks;
            const sx = toSx(x);
            ctx.beginPath(); ctx.moveTo(sx, pad.top); ctx.lineTo(sx, H - pad.bottom); ctx.stroke();
        }
        for (let i = 0; i <= yTicks; i++) {
            const y = yMin + i * (yMax - yMin) / yTicks;
            const sy = toSy(y);
            ctx.beginPath(); ctx.moveTo(pad.left, sy); ctx.lineTo(W - pad.right, sy); ctx.stroke();
        }

        // Axis labels
        ctx.fillStyle = 'rgba(255,255,255,0.35)';
        ctx.font = '10px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        for (let i = 0; i <= xTicks; i++) {
            const x = xMin + i * (xMax - xMin) / xTicks;
            ctx.fillText(x.toFixed(x > 100 ? 0 : 1), toSx(x), H - pad.bottom + 14);
        }
        ctx.textAlign = 'right';
        for (let i = 0; i <= yTicks; i++) {
            const y = yMin + i * (yMax - yMin) / yTicks;
            ctx.fillText(y.toFixed(y > 100 ? 0 : 1), pad.left - 6, toSy(y) + 4);
        }

        // Axis titles
        ctx.fillStyle = 'rgba(200,255,1,0.5)';
        ctx.font = 'bold 10px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(xLabel, pad.left + pw / 2, H - 2);
        ctx.save();
        ctx.translate(12, pad.top + ph / 2);
        ctx.rotate(-Math.PI / 2);
        ctx.fillText(yLabel, 0, 0);
        ctx.restore();

        // Axes
        ctx.strokeStyle = 'rgba(255,255,255,0.2)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(pad.left, pad.top);
        ctx.lineTo(pad.left, H - pad.bottom);
        ctx.lineTo(W - pad.right, H - pad.bottom);
        ctx.stroke();

        // Solution curve
        ctx.strokeStyle = '#C8FF01';
        ctx.lineWidth = 2.5;
        ctx.shadowColor = '#C8FF01';
        ctx.shadowBlur = 8;
        ctx.beginPath();
        ctx.moveTo(toSx(pts[0].x), toSy(pts[0].y));
        for (let i = 1; i < pts.length; i++) {
            ctx.lineTo(toSx(pts[i].x), toSy(pts[i].y));
        }
        ctx.stroke();
        ctx.shadowBlur = 0;

        // IC dot
        ctx.fillStyle = '#FFCE00';
        ctx.beginPath();
        ctx.arc(toSx(pts[0].x), toSy(pts[0].y), 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 1.5;
        ctx.stroke();
    }

    function buildApps() {
        const grid = document.getElementById('apps-grid');
        grid.innerHTML = '';
        APPLICATIONS.forEach((app, idx) => {
            const card = document.createElement('div');
            card.className = 'app-card';
            const paramsHTML = app.params.map(p => {
                const displayVal = p.divisor ? (p.value / p.divisor).toFixed(2) : p.value;
                return `<div class="app-param">
                    <label>${p.label}</label>
                    <input type="range" data-param="${p.id}" min="${p.min}" max="${p.max}" value="${p.value}" step="${p.step}" data-divisor="${p.divisor || 1}">
                    <span class="param-val" data-for="${p.id}">${displayVal}</span>
                </div>`;
            }).join('');

            card.innerHTML = `
                <div class="app-card-header">
                    <div class="app-card-icon">${app.icon}</div>
                    <div>
                        <h3>${app.name}</h3>
                        <span class="app-tag">${app.tag}</span>
                    </div>
                </div>
                <div class="app-card-body">
                    <p class="app-desc">${app.desc}</p>
                    <div class="app-equation">\\(${app.equation}\\)</div>
                    <div class="app-params">${paramsHTML}</div>
                </div>
                <canvas class="app-card-canvas" id="app-cv-${idx}"></canvas>
                <div class="app-card-footer">
                    <button class="btn-simulate" data-idx="${idx}">▶ Simular</button>
                    <button class="btn-load-in-campo" data-idx="${idx}">📊 Abrir en EDO Escalar</button>
                </div>`;
            grid.appendChild(card);

            // Slider live update
            card.querySelectorAll('input[type="range"]').forEach(slider => {
                slider.addEventListener('input', () => {
                    const divs = parseFloat(slider.dataset.divisor) || 1;
                    const display = card.querySelector(`.param-val[data-for="${slider.dataset.param}"]`);
                    display.textContent = divs > 1 ? (parseFloat(slider.value) / divs).toFixed(2) : slider.value;
                });
            });

            // Simulate button
            card.querySelector('.btn-simulate').addEventListener('click', () => {
                const p = {};
                card.querySelectorAll('input[type="range"]').forEach(sl => {
                    const divs = parseFloat(sl.dataset.divisor) || 1;
                    p[sl.dataset.param] = parseFloat(sl.value) / divs;
                });
                const result = app.solve(p);
                const cv = document.getElementById(`app-cv-${idx}`);
                drawAppCanvas(cv, result);
            });

            // Load in EDO Escalar
            card.querySelector('.btn-load-in-campo').addEventListener('click', () => {
                const p = {};
                card.querySelectorAll('input[type="range"]').forEach(sl => {
                    const divs = parseFloat(sl.dataset.divisor) || 1;
                    p[sl.dataset.param] = parseFloat(sl.value) / divs;
                });
                const expr = app.scalarExpr(p);
                document.getElementById('eq-input-campo').value = expr;
                tabs.forEach(t => t.classList.remove('active'));
                contents.forEach(c => c.classList.remove('active'));
                tabs[2].classList.add('active');
                document.getElementById('tab-campo').classList.add('active');
                campoRenderer.curves = [];
                updateCampo();
            });
        });

        // Auto-simulate all on first load
        requestAnimationFrame(() => {
            APPLICATIONS.forEach((app, idx) => {
                const p = {};
                app.params.forEach(param => {
                    p[param.id] = param.divisor ? param.value / param.divisor : param.value;
                });
                const result = app.solve(p);
                const cv = document.getElementById(`app-cv-${idx}`);
                if (cv) drawAppCanvas(cv, result);
            });
            if (window.MathJax) MathJax.typeset();
        });
    }

    // =============================================
    // ---- APLICACIONES DE SISTEMAS DE EDOs ----
    // =============================================
    const SYS_APPLICATIONS = [
        {
            id: 'predator-prey',
            icon: '🐺',
            name: 'Depredador – Presa (Lotka-Volterra)',
            tag: 'Ecología',
            desc: 'Las poblaciones de presas y depredadores oscilan cíclicamente: más presas → más depredadores → menos presas → menos depredadores.',
            eqDx: '\\alpha x - \\beta x y',
            eqDy: '\\delta x y - \\gamma y',
            params: [
                { id: 'alpha', label: 'α (crec. presa)', min: 1, max: 30, value: 10, step: 1, divisor: 10 },
                { id: 'beta', label: 'β (depredación)', min: 1, max: 20, value: 5, step: 1, divisor: 10 },
                { id: 'delta', label: 'δ (efic. depredador)', min: 1, max: 20, value: 2, step: 1, divisor: 10 },
                { id: 'gamma', label: 'γ (muerte depred.)', min: 1, max: 30, value: 8, step: 1, divisor: 10 }
            ],
            ic: { x0: 2, y0: 1 },
            makeFns(p) {
                return {
                    fx: (x, y) => p.alpha * x - p.beta * x * y,
                    fy: (x, y) => p.delta * x * y - p.gamma * y
                };
            },
            systemExpr: p => ({ dx: `${p.alpha}*x - ${p.beta}*x*y`, dy: `${p.delta}*x*y - ${p.gamma}*y` })
        },
        {
            id: 'sir-model',
            icon: '🦠',
            name: 'Modelo SIR (Epidemiología)',
            tag: 'Salud Pública',
            desc: 'Susceptibles (S) se infectan al contactar infectados (I) con tasa β, e infectados se recuperan (R) con tasa γ. Aquí graficamos S vs I.',
            eqDx: '-\\beta S I',
            eqDy: '\\beta S I - \\gamma I',
            params: [
                { id: 'beta', label: 'β (contagio)', min: 1, max: 20, value: 5, step: 1, divisor: 10 },
                { id: 'gamma', label: 'γ (recuperación)', min: 1, max: 20, value: 10, step: 1, divisor: 10 },
                { id: 'S0', label: 'S₀', min: 5, max: 20, value: 10, step: 1, divisor: 10 },
                { id: 'I0', label: 'I₀', min: 1, max: 10, value: 1, step: 1, divisor: 10 }
            ],
            ic: null, // computed from params
            makeFns(p) {
                return {
                    fx: (x, y) => -p.beta * x * y,
                    fy: (x, y) => p.beta * x * y - p.gamma * y
                };
            },
            getIC(p) { return { x0: p.S0, y0: p.I0 }; },
            systemExpr: p => ({ dx: `-(${p.beta})*x*y`, dy: `(${p.beta})*x*y - (${p.gamma})*y` }),
            xName: 'S', yName: 'I'
        },
        {
            id: 'harmonic-damped',
            icon: '🔩',
            name: 'Oscilador Amortiguado',
            tag: 'Ing. Mecánica',
            desc: 'Un sistema masa-resorte-amortiguador. La posición oscila con amplitud decreciente hasta alcanzar el equilibrio.',
            eqDx: 'v',
            eqDy: '-\\frac{k}{m}x - \\frac{c}{m}v',
            params: [
                { id: 'k', label: 'k (rigidez)', min: 1, max: 50, value: 10, step: 1 },
                { id: 'm', label: 'm (masa)', min: 1, max: 20, value: 2, step: 1 },
                { id: 'c', label: 'c (amortiguamiento)', min: 0, max: 20, value: 3, step: 1, divisor: 10 },
                { id: 'x0', label: 'x₀ (posición)', min: -5, max: 5, value: 3, step: 1 }
            ],
            ic: null,
            makeFns(p) {
                return {
                    fx: (x, y) => y,
                    fy: (x, y) => -(p.k / p.m) * x - (p.c / p.m) * y
                };
            },
            getIC(p) { return { x0: p.x0, y0: 0 }; },
            systemExpr: p => ({ dx: 'y', dy: `-(${p.k}/${p.m})*x - (${p.c}/${p.m})*y` }),
            xName: 'x', yName: 'v'
        },
        {
            id: 'pendulum',
            icon: '🕰️',
            name: 'Péndulo No Lineal',
            tag: 'Física',
            desc: 'Un péndulo real con fricción viscosa. El ángulo θ oscila y eventualmente se detiene. Grande ángulos revelan no linealidad.',
            eqDx: '\\omega',
            eqDy: '-\\frac{g}{L}\\sin(\\theta) - b\\omega',
            params: [
                { id: 'g', label: 'g (m/s²)', min: 5, max: 20, value: 9.8, step: 0.1 },
                { id: 'L', label: 'L (m)', min: 1, max: 10, value: 2, step: 1 },
                { id: 'b', label: 'b (fricción)', min: 0, max: 20, value: 3, step: 1, divisor: 10 },
                { id: 'theta0', label: 'θ₀ (rad)', min: 1, max: 31, value: 25, step: 1, divisor: 10 }
            ],
            ic: null,
            makeFns(p) {
                return {
                    fx: (x, y) => y,
                    fy: (x, y) => -(p.g / p.L) * Math.sin(x) - p.b * y
                };
            },
            getIC(p) { return { x0: p.theta0, y0: 0 }; },
            systemExpr: p => ({ dx: 'y', dy: `-(${p.g}/${p.L})*sin(x) - ${p.b}*y` }),
            xName: 'θ', yName: 'ω'
        },
        {
            id: 'competition',
            icon: '🌿',
            name: 'Competencia de Especies',
            tag: 'Ecología',
            desc: 'Dos especies compiten por el mismo recurso. Sus poblaciones se inhiben mutuamente según los coeficientes de competencia.',
            eqDx: 'r_1 x(1 - \\frac{x + \\alpha y}{K_1})',
            eqDy: 'r_2 y(1 - \\frac{y + \\beta x}{K_2})',
            params: [
                { id: 'r1', label: 'r₁', min: 1, max: 20, value: 8, step: 1, divisor: 10 },
                { id: 'r2', label: 'r₂', min: 1, max: 20, value: 6, step: 1, divisor: 10 },
                { id: 'alpha', label: 'α (efecto y→x)', min: 1, max: 20, value: 5, step: 1, divisor: 10 },
                { id: 'beta', label: 'β (efecto x→y)', min: 1, max: 20, value: 8, step: 1, divisor: 10 }
            ],
            ic: { x0: 0.5, y0: 0.5 },
            K1: 10, K2: 10,
            makeFns(p) {
                const K1 = 10, K2 = 10;
                return {
                    fx: (x, y) => p.r1 * x * (1 - (x + p.alpha * y) / K1),
                    fy: (x, y) => p.r2 * y * (1 - (y + p.beta * x) / K2)
                };
            },
            systemExpr: p => ({
                dx: `${p.r1}*x*(1 - (x + ${p.alpha}*y)/10)`,
                dy: `${p.r2}*y*(1 - (y + ${p.beta}*x)/10)`
            })
        },
        {
            id: 'romeo-juliet',
            icon: '💕',
            name: 'Romeo y Julieta (Dinámica Afectiva)',
            tag: 'Modelado Social',
            desc: 'Romeo responde al afecto de Julieta y viceversa, con sus propios estilos emocionales. Un modelo lineal que puede generar amor cíclico o divergente.',
            eqDx: 'a R + b J',
            eqDy: 'c R + d J',
            params: [
                { id: 'a', label: 'a (Romeo→sí)', min: -10, max: 10, value: 0, step: 1, divisor: 10 },
                { id: 'b', label: 'b (Julieta→Romeo)', min: -10, max: 10, value: 8, step: 1, divisor: 10 },
                { id: 'c', label: 'c (Romeo→Julieta)', min: -10, max: 10, value: -5, step: 1, divisor: 10 },
                { id: 'd', label: 'd (Julieta→sí)', min: -10, max: 10, value: 0, step: 1, divisor: 10 }
            ],
            ic: { x0: 1, y0: 1 },
            makeFns(p) {
                return {
                    fx: (x, y) => p.a * x + p.b * y,
                    fy: (x, y) => p.c * x + p.d * y
                };
            },
            systemExpr: p => ({ dx: `${p.a}*x + ${p.b}*y`, dy: `${p.c}*x + ${p.d}*y` }),
            xName: 'R', yName: 'J'
        }
    ];

    // Draw phase portrait for system app (supports partial drawing for animation)
    function drawSysPhase(canvas, pts, xN, yN, drawUpTo) {
        const ctx = canvas.getContext('2d');
        const dpr = window.devicePixelRatio || 1;
        const rect = canvas.getBoundingClientRect();
        canvas.width = rect.width * dpr;
        canvas.height = rect.height * dpr;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        const W = rect.width, H = rect.height;
        if (!pts || pts.length < 2) return;

        const n = (drawUpTo != null) ? Math.min(drawUpTo, pts.length) : pts.length;

        const pad = { left: 44, right: 14, top: 14, bottom: 32 };
        const pw = W - pad.left - pad.right;
        const ph = H - pad.top - pad.bottom;

        // Always compute range from ALL points for stable axes during animation
        let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
        pts.forEach(p => { xMin = Math.min(xMin, p.x); xMax = Math.max(xMax, p.x); yMin = Math.min(yMin, p.y); yMax = Math.max(yMax, p.y); });
        const xPad = (xMax - xMin) * 0.08 || 1;
        const yPad = (yMax - yMin) * 0.08 || 1;
        xMin -= xPad; xMax += xPad; yMin -= yPad; yMax += yPad;

        const toSx = x => pad.left + (x - xMin) / (xMax - xMin) * pw;
        const toSy = y => pad.top + (1 - (y - yMin) / (yMax - yMin)) * ph;

        ctx.fillStyle = 'rgba(15, 26, 6, 0.9)';
        ctx.fillRect(0, 0, W, H);

        // Grid
        ctx.strokeStyle = 'rgba(255,255,255,0.06)';
        ctx.lineWidth = 0.5;
        for (let i = 0; i <= 5; i++) {
            const sx = pad.left + i * pw / 5;
            ctx.beginPath(); ctx.moveTo(sx, pad.top); ctx.lineTo(sx, H - pad.bottom); ctx.stroke();
            const sy = pad.top + i * ph / 5;
            ctx.beginPath(); ctx.moveTo(pad.left, sy); ctx.lineTo(W - pad.right, sy); ctx.stroke();
        }

        // Axes
        ctx.strokeStyle = 'rgba(255,255,255,0.15)';
        ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(pad.left, pad.top); ctx.lineTo(pad.left, H - pad.bottom); ctx.lineTo(W - pad.right, H - pad.bottom); ctx.stroke();

        // Labels
        ctx.fillStyle = 'rgba(200,255,1,0.5)';
        ctx.font = 'bold 10px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(xN || 'x', pad.left + pw / 2, H - 4);
        ctx.save(); ctx.translate(10, pad.top + ph / 2); ctx.rotate(-Math.PI / 2); ctx.fillText(yN || 'y', 0, 0); ctx.restore();

        // Tick values
        ctx.fillStyle = 'rgba(255,255,255,0.3)';
        ctx.font = '9px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        for (let i = 0; i <= 4; i++) {
            const v = xMin + i * (xMax - xMin) / 4;
            ctx.fillText(v.toFixed(1), toSx(v), H - pad.bottom + 12);
        }
        ctx.textAlign = 'right';
        for (let i = 0; i <= 4; i++) {
            const v = yMin + i * (yMax - yMin) / 4;
            ctx.fillText(v.toFixed(1), pad.left - 4, toSy(v) + 3);
        }

        // Trajectory (draw only up to n points)
        if (n >= 2) {
            // Faint trail for full path preview
            ctx.strokeStyle = 'rgba(200,255,1,0.12)';
            ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.moveTo(toSx(pts[0].x), toSy(pts[0].y));
            for (let i = 1; i < pts.length; i++) ctx.lineTo(toSx(pts[i].x), toSy(pts[i].y));
            ctx.stroke();

            // Bright active portion
            ctx.strokeStyle = '#C8FF01';
            ctx.lineWidth = 2.5;
            ctx.shadowColor = '#C8FF01';
            ctx.shadowBlur = 8;
            ctx.beginPath();
            ctx.moveTo(toSx(pts[0].x), toSy(pts[0].y));
            for (let i = 1; i < n; i++) ctx.lineTo(toSx(pts[i].x), toSy(pts[i].y));
            ctx.stroke();
            ctx.shadowBlur = 0;
        }

        // IC dot at start
        ctx.fillStyle = 'rgba(200,255,1,0.4)';
        ctx.beginPath(); ctx.arc(toSx(pts[0].x), toSy(pts[0].y), 4, 0, Math.PI * 2); ctx.fill();

        // Moving dot at current position
        const cur = pts[Math.max(0, n - 1)];
        ctx.fillStyle = '#FFCE00';
        ctx.shadowColor = '#FFCE00';
        ctx.shadowBlur = 10;
        ctx.beginPath(); ctx.arc(toSx(cur.x), toSy(cur.y), 6, 0, Math.PI * 2); ctx.fill();
        ctx.shadowBlur = 0;
        ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();

        // Store mapping info on the canvas for drag interaction
        canvas._phaseMap = { xMin, xMax, yMin, yMax, pad, W, H };
    }

    // Draw time series for system app (supports partial drawing for animation)
    function drawSysTime(canvas, pts, xN, yN, drawUpTo) {
        const ctx = canvas.getContext('2d');
        const dpr = window.devicePixelRatio || 1;
        const rect = canvas.getBoundingClientRect();
        canvas.width = rect.width * dpr;
        canvas.height = rect.height * dpr;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        const W = rect.width, H = rect.height;
        if (!pts || pts.length < 2) return;

        const n = (drawUpTo != null) ? Math.min(drawUpTo, pts.length) : pts.length;

        const pad = { left: 44, right: 14, top: 14, bottom: 32 };
        const pw = W - pad.left - pad.right;
        const ph = H - pad.top - pad.bottom;

        const h = 0.02;
        const tMax = (pts.length - 1) * h;
        let yMin = Infinity, yMax = -Infinity;
        // Range from ALL points for stable axes
        pts.forEach(p => { yMin = Math.min(yMin, p.x, p.y); yMax = Math.max(yMax, p.x, p.y); });
        const yPad = (yMax - yMin) * 0.08 || 1;
        yMin -= yPad; yMax += yPad;

        const toSx = t => pad.left + (t / tMax) * pw;
        const toSy = v => pad.top + (1 - (v - yMin) / (yMax - yMin)) * ph;

        ctx.fillStyle = 'rgba(15, 26, 6, 0.9)';
        ctx.fillRect(0, 0, W, H);

        // Grid
        ctx.strokeStyle = 'rgba(255,255,255,0.06)';
        ctx.lineWidth = 0.5;
        for (let i = 0; i <= 5; i++) {
            const sx = pad.left + i * pw / 5;
            ctx.beginPath(); ctx.moveTo(sx, pad.top); ctx.lineTo(sx, H - pad.bottom); ctx.stroke();
            const sy = pad.top + i * ph / 5;
            ctx.beginPath(); ctx.moveTo(pad.left, sy); ctx.lineTo(W - pad.right, sy); ctx.stroke();
        }

        // Axes
        ctx.strokeStyle = 'rgba(255,255,255,0.15)';
        ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(pad.left, pad.top); ctx.lineTo(pad.left, H - pad.bottom); ctx.lineTo(W - pad.right, H - pad.bottom); ctx.stroke();

        ctx.fillStyle = 'rgba(200,255,1,0.5)';
        ctx.font = 'bold 10px Montserrat, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('t', pad.left + pw / 2, H - 4);

        // Tick values
        ctx.fillStyle = 'rgba(255,255,255,0.3)';
        ctx.font = '9px Montserrat, sans-serif';
        for (let i = 0; i <= 4; i++) {
            const t = i * tMax / 4;
            ctx.fillText(t.toFixed(1), toSx(t), H - pad.bottom + 12);
        }
        ctx.textAlign = 'right';
        for (let i = 0; i <= 4; i++) {
            const v = yMin + i * (yMax - yMin) / 4;
            ctx.fillText(v.toFixed(1), pad.left - 4, toSy(v) + 3);
        }

        // x(t) curve — draw up to n
        ctx.strokeStyle = '#C8FF01';
        ctx.lineWidth = 2;
        ctx.shadowColor = '#C8FF01';
        ctx.shadowBlur = 4;
        ctx.beginPath();
        for (let i = 0; i < n; i++) ctx[i === 0 ? 'moveTo' : 'lineTo'](toSx(i * h), toSy(pts[i].x));
        ctx.stroke();
        ctx.shadowBlur = 0;

        // y(t) curve — draw up to n
        ctx.strokeStyle = '#FFCE00';
        ctx.lineWidth = 2;
        ctx.shadowColor = '#FFCE00';
        ctx.shadowBlur = 4;
        ctx.beginPath();
        for (let i = 0; i < n; i++) ctx[i === 0 ? 'moveTo' : 'lineTo'](toSx(i * h), toSy(pts[i].y));
        ctx.stroke();
        ctx.shadowBlur = 0;

        // Moving dots at current time
        if (n >= 1) {
            const t = (n - 1) * h;
            const cur = pts[n - 1];
            // x dot
            ctx.fillStyle = '#C8FF01';
            ctx.beginPath(); ctx.arc(toSx(t), toSy(cur.x), 4, 0, Math.PI * 2); ctx.fill();
            ctx.strokeStyle = '#fff'; ctx.lineWidth = 1; ctx.stroke();
            // y dot
            ctx.fillStyle = '#FFCE00';
            ctx.beginPath(); ctx.arc(toSx(t), toSy(cur.y), 4, 0, Math.PI * 2); ctx.fill();
            ctx.strokeStyle = '#fff'; ctx.lineWidth = 1; ctx.stroke();

            // Vertical time indicator line
            ctx.strokeStyle = 'rgba(255,255,255,0.15)';
            ctx.lineWidth = 1;
            ctx.setLineDash([4, 4]);
            ctx.beginPath(); ctx.moveTo(toSx(t), pad.top); ctx.lineTo(toSx(t), H - pad.bottom); ctx.stroke();
            ctx.setLineDash([]);
        }

        // Legend
        ctx.font = 'bold 10px Montserrat, sans-serif';
        ctx.fillStyle = '#C8FF01';
        ctx.textAlign = 'left';
        ctx.fillText(xN || 'x(t)', pad.left + 6, pad.top + 12);
        ctx.fillStyle = '#FFCE00';
        ctx.fillText(yN || 'y(t)', pad.left + 6, pad.top + 24);
    }

    function buildSysApps() {
        const grid = document.getElementById('sys-apps-grid');
        grid.innerHTML = '';
        SYS_APPLICATIONS.forEach((app, idx) => {
            const card = document.createElement('div');
            card.className = 'app-card';
            const paramsHTML = app.params.map(p => {
                const displayVal = p.divisor ? (p.value / p.divisor).toFixed(2) : p.value;
                return `<div class="app-param">
                    <label>${p.label}</label>
                    <input type="range" data-param="${p.id}" min="${p.min}" max="${p.max}" value="${p.value}" step="${p.step}" data-divisor="${p.divisor || 1}">
                    <span class="param-val" data-for="${p.id}">${displayVal}</span>
                </div>`;
            }).join('');

            const xN = app.xName || 'x';
            const yN = app.yName || 'y';
            card.innerHTML = `
                <div class="app-card-header">
                    <div class="app-card-icon">${app.icon}</div>
                    <div>
                        <h3>${app.name}</h3>
                        <span class="app-tag">${app.tag}</span>
                    </div>
                </div>
                <div class="app-card-body">
                    <p class="app-desc">${app.desc}</p>
                    <div class="app-sys-equations">
                        \\(\\frac{d${xN}}{dt} = ${app.eqDx}\\)<br>
                        \\(\\frac{d${yN}}{dt} = ${app.eqDy}\\)
                    </div>
                    <div class="app-params">${paramsHTML}</div>
                </div>
                <div class="sys-canvas-wrap">
                    <div class="sys-canvas-col">
                        <span class="sys-canvas-label">Retrato de Fase</span>
                        <canvas id="sysapp-phase-${idx}"></canvas>
                    </div>
                    <div class="sys-canvas-col">
                        <span class="sys-canvas-label">Evolución Temporal</span>
                        <canvas id="sysapp-time-${idx}"></canvas>
                    </div>
                </div>
                <div class="app-card-footer">
                    <button class="btn-simulate" data-idx="${idx}">▶ Simular</button>
                    <button class="btn-load-in-campo" data-idx="${idx}">🔄 Abrir en Sistemas</button>
                </div>`;
            grid.appendChild(card);

            // Slider live update
            card.querySelectorAll('input[type="range"]').forEach(slider => {
                slider.addEventListener('input', () => {
                    const divs = parseFloat(slider.dataset.divisor) || 1;
                    const display = card.querySelector(`.param-val[data-for="${slider.dataset.param}"]`);
                    display.textContent = divs > 1 ? (parseFloat(slider.value) / divs).toFixed(2) : slider.value;
                });
            });

            function simulateCard() {
                const p = {};
                card.querySelectorAll('input[type="range"]').forEach(sl => {
                    const divs = parseFloat(sl.dataset.divisor) || 1;
                    p[sl.dataset.param] = parseFloat(sl.value) / divs;
                });
                const { fx, fy } = app.makeFns(p);
                const ic = app.getIC ? app.getIC(p) : app.ic;
                // Use animated draw via simulateFromIC
                simulateFromIC(ic.x0, ic.y0, true);
            }

            card.querySelector('.btn-simulate').addEventListener('click', simulateCard);

            // ---- Interactive drag on phase portrait ----
            const phaseCanvas = document.getElementById(`sysapp-phase-${idx}`);
            const timeCanvas = document.getElementById(`sysapp-time-${idx}`);
            let _cardFx = null, _cardFy = null;

            // Helper: get current params & fns from card sliders
            function getCardState() {
                const p = {};
                card.querySelectorAll('input[type="range"]').forEach(sl => {
                    const divs = parseFloat(sl.dataset.divisor) || 1;
                    p[sl.dataset.param] = parseFloat(sl.value) / divs;
                });
                const { fx, fy } = app.makeFns(p);
                return { fx, fy, p };
            }

            let _animId = null; // animation frame ID for cancellation

            function simulateFromIC(x0, y0, animate) {
                // Cancel any running animation
                if (_animId) { cancelAnimationFrame(_animId); _animId = null; }

                const { fx, fy } = getCardState();
                const pts = SystemSolver.solve(fx, fy, x0, y0, 0.02, 800);

                if (!animate) {
                    // Instant draw (used during continuous drag)
                    drawSysPhase(phaseCanvas, pts, xN, yN);
                    drawSysTime(timeCanvas, pts, xN + '(t)', yN + '(t)');
                    return;
                }

                // Animated progressive draw
                const totalPts = pts.length;
                const durationMs = 2000; // animation duration
                const startTime = performance.now();

                function animStep(now) {
                    const elapsed = now - startTime;
                    const progress = Math.min(elapsed / durationMs, 1);
                    // Ease-out for smooth deceleration
                    const eased = 1 - Math.pow(1 - progress, 2);
                    const n = Math.max(2, Math.floor(eased * totalPts));

                    drawSysPhase(phaseCanvas, pts, xN, yN, n);
                    drawSysTime(timeCanvas, pts, xN + '(t)', yN + '(t)', n);

                    if (progress < 1) {
                        _animId = requestAnimationFrame(animStep);
                    } else {
                        _animId = null;
                    }
                }
                _animId = requestAnimationFrame(animStep);
            }

            // Convert pixel position on canvas to data coordinates
            function pixelToData(canvasEl, px, py) {
                const m = canvasEl._phaseMap;
                if (!m) return null;
                const dataX = m.xMin + (px - m.pad.left) / (m.W - m.pad.left - m.pad.right) * (m.xMax - m.xMin);
                const dataY = m.yMax - (py - m.pad.top) / (m.H - m.pad.top - m.pad.bottom) * (m.yMax - m.yMin);
                return { x: dataX, y: dataY };
            }

            let isDragging = false;

            function onDragStart(e) {
                e.preventDefault();
                isDragging = true;
                phaseCanvas.style.cursor = 'grabbing';
                const pos = getEventPos(e);
                const data = pixelToData(phaseCanvas, pos.x, pos.y);
                if (data) simulateFromIC(data.x, data.y, true); // animate on click
            }
            function onDragMove(e) {
                if (!isDragging) return;
                e.preventDefault();
                const pos = getEventPos(e);
                const data = pixelToData(phaseCanvas, pos.x, pos.y);
                if (data) simulateFromIC(data.x, data.y, false); // instant on drag
            }
            function onDragEnd() {
                if (isDragging) {
                    isDragging = false;
                    phaseCanvas.style.cursor = 'crosshair';
                    // Re-animate from the last position on release
                    const m = phaseCanvas._phaseMap;
                    // No re-animate needed — just keep current state
                }
            }
            function getEventPos(e) {
                const rect = phaseCanvas.getBoundingClientRect();
                const touch = e.touches ? e.touches[0] : e;
                return { x: touch.clientX - rect.left, y: touch.clientY - rect.top };
            }

            phaseCanvas.style.cursor = 'crosshair';
            phaseCanvas.addEventListener('mousedown', onDragStart);
            phaseCanvas.addEventListener('mousemove', onDragMove);
            window.addEventListener('mouseup', onDragEnd);
            phaseCanvas.addEventListener('touchstart', onDragStart, { passive: false });
            phaseCanvas.addEventListener('touchmove', onDragMove, { passive: false });
            phaseCanvas.addEventListener('touchend', onDragEnd);

            // Load in Sistemas tab
            card.querySelector('.btn-load-in-campo').addEventListener('click', () => {
                const p = {};
                card.querySelectorAll('input[type="range"]').forEach(sl => {
                    const divs = parseFloat(sl.dataset.divisor) || 1;
                    p[sl.dataset.param] = parseFloat(sl.value) / divs;
                });
                const exprs = app.systemExpr(p);
                document.getElementById('sys-eq-dx').value = exprs.dx;
                document.getElementById('sys-eq-dy').value = exprs.dy;
                tabs.forEach(t => t.classList.remove('active'));
                contents.forEach(c => c.classList.remove('active'));
                tabs[3].classList.add('active');
                document.getElementById('tab-sistemas').classList.add('active');
                sysRenderer.trajectories = [];
                updateSystem();
            });
        });

        // Auto-simulate on load
        requestAnimationFrame(() => {
            SYS_APPLICATIONS.forEach((app, idx) => {
                const p = {};
                app.params.forEach(param => {
                    p[param.id] = param.divisor ? param.value / param.divisor : param.value;
                });
                const { fx, fy } = app.makeFns(p);
                const ic = app.getIC ? app.getIC(p) : app.ic;
                const pts = SystemSolver.solve(fx, fy, ic.x0, ic.y0, 0.02, 800);
                const xN = app.xName || 'x';
                const yN = app.yName || 'y';
                drawSysPhase(document.getElementById(`sysapp-phase-${idx}`), pts, xN, yN);
                drawSysTime(document.getElementById(`sysapp-time-${idx}`), pts, xN + '(t)', yN + '(t)');
            });
            if (window.MathJax) MathJax.typeset();
        });
    }

    // ---- INIT ----
    updateCampo();
    buildApps();
    buildSysApps();

    // Typeset MathJax after load
    setTimeout(() => { if (window.MathJax) MathJax.typeset(); }, 1000);
});
