import { useStore } from '../state/store';
import { RAD } from '../core/math/linalg';
import { JOINT_COLORS } from './controls';

export function ModelTab() {
  const model = useStore((s) => s.scenario.model);
  const result = useStore((s) => s.result);
  return (
    <div className="charts-grid">
      <div className="card" style={{ overflow: 'auto' }}>
        <h4>Robotermodell „{model.name}“ <span className="badge example">Beispielparameter – keine Herstellerdaten</span></h4>
        <table className="data">
          <thead><tr><th>Achse</th><th>Achse lokal</th><th>Offset (mm)</th><th>Grenzen °</th><th>v °/s</th><th>a °/s²</th><th>Ruck °/s³</th><th>τmax Nm</th><th>Glied kg</th><th>Rotor kg·m²</th><th>b / τc</th></tr></thead>
          <tbody>
            {model.joints.map((j, k) => (
              <tr key={k}>
                <td style={{ color: JOINT_COLORS[k], fontWeight: 600 }}>{j.name}</td>
                <td>{j.axis}</td>
                <td>{j.offset.map((v) => (v * 1000).toFixed(0)).join(', ')}</td>
                <td>{(j.limits[0] * RAD).toFixed(0)} … {(j.limits[1] * RAD).toFixed(0)}</td>
                <td>{(j.vmax * RAD).toFixed(0)}</td>
                <td>{(j.amax * RAD).toFixed(0)}</td>
                <td>{(j.jmax * RAD).toFixed(0)}</td>
                <td>{j.torqueMax}</td>
                <td>{j.link.mass}</td>
                <td>{j.armature}</td>
                <td>{j.viscous} / {j.coulomb}</td>
              </tr>
            ))}
          </tbody>
        </table>
        <div className="hint" style={{ marginTop: 6 }}>Kinematik „URDF-artig“: konstante Verschiebung (im Elternsystem) + Drehung um lokale Achse. Zentralhand: Achsen J4/J5/J6 schneiden sich im Handwurzelpunkt. Reichweite ca. {model.reach} m, Nennlast {model.ratedPayload} kg (Beispiel).</div>
      </div>
      <div className="card prose">
        <h4>Verfahren & Annahmen <span className="badge sim">vereinfachte Modelle</span></h4>
        <h3>Kinematik & IK</h3>
        <p>Vorwärtskinematik als Kette homogener Transformationen; geometrische Jacobi-Matrix. Inverse Kinematik numerisch mit gedämpften kleinsten Quadraten (Levenberg-Marquardt), adaptive Dämpfung, Gelenkgrenzen per Clamping, Startwert = vorherige Lösung (Konfigurationstreue).</p>
        <h3>Planung</h3>
        <p><b>PTP</b>: Gerade im Gelenkraum, alle Achsen synchron. <b>LIN</b>: Gerade des TCP, Orientierung per Slerp, IK je Bahnpunkt. <b>SPLINE</b>: C2-Spline (zentripetale Knoten) durch Zwischenpunkte, nach Bogenlänge parametriert. <b>RRT-Connect</b>: Stichproben-Planer im Gelenkraum mit Kollisionsabstand, Shortcutting, Genauhalt an Wegpunkten (optional C2-Glättung).</p>
        <h3>Zeitparametrierung</h3>
        <p>Pfad q(s) + Profil s(t) (S-Kurve, Trapez, Polynom 5). Grenzen für ṡ, s̈, s⃛ aus Gelenk- und TCP-Grenzen; Krümmungsterme werden per gleichmäßiger Zeitstreckung (q̇ ∝ 1/k, q̈ ∝ 1/k², Ruck ∝ 1/k³) eingehalten. Optional momentenbasierte Zeitskalierung nach Hollerbach (1984): τ<sub>k</sub> = g + (τ − g)/k².</p>
        <h3>Dynamik</h3>
        <p>Rekursiver Newton-Euler (starre Glieder) inkl. Werkzeug und Nutzlast (Steiner), Rotorträgheit, viskoser + geglätteter Coulomb-Reibung und externer TCP-Kraft (−Jᵀ·F). Energie = positive mechanische Arbeit + Kupferverlust-Näherung 0,3 W/Nm·τmax·(τ/τmax)².</p>
        <h3>Kollision</h3>
        <p>Roboter als Kapseln, Hindernisse als orientierte Quader/Zylinder; exakter Kapsel-Abstand über Golden-Section-Suche auf der konvexen SDF. Selbstkollision nur für ausgewählte Paare; Abtastung der Bewegung mit {result?.samples.length ? `${((result.samples[1].t - result.samples[0].t) * 1000).toFixed(0)} ms` : 'Δt'} (kurze Durchdringungen zwischen Abtastpunkten sind möglich).</p>
        <p>Ausführliche Herleitung: <code>docs/MODEL.md</code> im Repository.</p>
      </div>
    </div>
  );
}
