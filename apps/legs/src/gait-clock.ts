interface TrackEntry {
  track: HTMLElement;
  barA: HTMLElement;
  barB: HTMLElement;
  head: HTMLElement;
  valEl: HTMLElement;
}

export class GaitClockWidget {
  private readonly tracks = new Map<string, TrackEntry>();

  constructor(
    private readonly container: HTMLElement,
    private legIds: readonly string[],
    private phases: Record<string, number>,
    private getDutyFactor: () => number,
    private readonly onPhaseDrag: (leg: string, newPhase: number) => void,
  ) {
    container.className = 'gait-clock';
    this.rebuild(legIds, phases);
  }

  rebuild(legIds: readonly string[], phases: Record<string, number>): void {
    this.legIds = legIds;
    this.phases = phases;
    this.tracks.clear();
    this.container.innerHTML = '';

    for (const id of this.legIds) {
      const row = document.createElement('div');
      row.className = 'gait-row';

      const label = document.createElement('span');
      label.textContent = id.toUpperCase();
      label.style.width = '22px';
      label.style.fontWeight = '600';

      const track = document.createElement('div');
      track.className = 'gait-track';
      track.tabIndex = 0;
      track.setAttribute('role', 'slider');
      track.setAttribute('aria-label', `${id.toUpperCase()} phase offset`);
      track.setAttribute('aria-valuemin', '0');
      track.setAttribute('aria-valuemax', '1');
      track.title = `Drag or use Left/Right arrows to shift ${id.toUpperCase()} phase offset (cycle)`;

      const barA = document.createElement('div');
      barA.className = 'gait-bar-swing';
      const barB = document.createElement('div');
      barB.className = 'gait-bar-swing';
      const head = document.createElement('div');
      head.className = 'gait-playhead';

      track.append(barA, barB, head);

      const valEl = document.createElement('span');
      valEl.className = 'num';
      valEl.style.width = '32px';
      valEl.style.color = 'var(--muted)';

      row.append(label, track, valEl);
      this.container.appendChild(row);

      this.tracks.set(id, { track, barA, barB, head, valEl });

      let dragging = false;
      let startX = 0;
      let startPhase = 0;

      track.addEventListener('pointerdown', (e) => {
        dragging = true;
        startX = e.clientX;
        startPhase = this.phases[id] ?? 0;
        track.setPointerCapture(e.pointerId);
      });

      track.addEventListener('pointermove', (e) => {
        if (!dragging) return;
        const w = Math.max(1, track.clientWidth);
        const delta = (e.clientX - startX) / w;
        const next = ((startPhase - delta) % 1 + 1) % 1;
        this.phases[id] = next;
        this.onPhaseDrag(id, next);
        this.render(0);
      });

      const endDrag = () => {
        dragging = false;
      };
      track.addEventListener('pointerup', endDrag);
      track.addEventListener('pointercancel', endDrag);

      track.addEventListener('keydown', (e) => {
        if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
          e.preventDefault();
          const step = e.key === 'ArrowRight' ? 0.05 : -0.05;
          const next = (((this.phases[id] ?? 0) + step) % 1 + 1) % 1;
          this.phases[id] = next;
          this.onPhaseDrag(id, next);
        }
      });
    }
  }

  render(cyclePhase: number): void {
    const beta = this.getDutyFactor();
    const swingWidth = Math.max(0.02, 1 - beta);

    for (const id of this.legIds) {
      const entry = this.tracks.get(id);
      if (!entry) continue;
      const offset = this.phases[id] ?? 0;
      const swingStart = ((beta - offset) % 1 + 1) % 1;
      const end = swingStart + swingWidth;

      if (end <= 1) {
        entry.barA.style.left = `${swingStart * 100}%`;
        entry.barA.style.width = `${swingWidth * 100}%`;
        entry.barB.style.display = 'none';
      } else {
        entry.barA.style.left = `${swingStart * 100}%`;
        entry.barA.style.width = `${(1 - swingStart) * 100}%`;
        entry.barB.style.display = 'block';
        entry.barB.style.left = '0%';
        entry.barB.style.width = `${(end - 1) * 100}%`;
      }

      entry.head.style.left = `${(cyclePhase % 1) * 100}%`;
      entry.valEl.textContent = offset.toFixed(2);
      entry.track.setAttribute('aria-valuenow', offset.toFixed(2));
    }
  }
}
