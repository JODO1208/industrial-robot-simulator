import { useEffect } from 'react';
import { useStore } from './state/store';
import { Scene } from './scene/Scene';
import { TopBar } from './ui/TopBar';
import { LeftPanel } from './ui/LeftPanel';
import { RightPanel } from './ui/RightPanel';
import { Timeline } from './ui/Timeline';
import { Dock } from './ui/Dock';
import { ViewportOverlay } from './ui/ViewportOverlay';
import { HoverTooltip } from './ui/HoverTooltip';

export default function App() {
  useEffect(() => {
    useStore.getState().replan();
    const onKey = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement)?.tagName;
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
      const s = useStore.getState();
      switch (e.key) {
        case ' ': e.preventDefault(); if (s.run === 'playing') s.pause(); else s.play(); break;
        case 'ArrowRight': s.step(1); break;
        case 'ArrowLeft': s.step(-1); break;
        case 'Home': s.reset(); break;
        case 'Escape': if (s.pickMode) s.setPickMode(null); else if (s.selection) s.select(null); else s.emergencyStop(0); break;
        case 'g': s.setGizmoMode('translate'); break;
        case 'r': s.setGizmoMode('rotate'); break;
        case 's': s.setGizmoMode('scale'); break;
        case 'Delete': case 'Backspace': if (s.selection?.type === 'obstacle') s.removeObstacle(s.selection.id); break;
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  return (
    <div className="app">
      <TopBar />
      <div className="main">
        <LeftPanel />
        <div className="center">
          <div className="viewport">
            <Scene />
            <ViewportOverlay />
          </div>
          <Timeline />
          <Dock />
        </div>
        <RightPanel />
      </div>
      <HoverTooltip />
    </div>
  );
}
