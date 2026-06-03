import React, { useEffect, useMemo, useRef, useState } from "react";

const clamp = (x, min, max) => Math.max(min, Math.min(max, x));

export default function App() {
  const MIN_CM = 0;
  const MAX_CM = 40;
  const TRACK_CM = MAX_CM - MIN_CM;

  const colors = {
    bg: "#eef2f7",
    panel: "#ffffff",
    panelSoft: "#f7f9fc",
    primary: "#0b2f78",
    primaryDark: "#07245c",
    primaryMid: "#1a4aa5",
    text: "#10213f",
    textSoft: "#4c5d7d",
    line: "#d8e1f0",
    beam1: "#0b2f78",
    beam2: "#1d4ca4",
    ball1: "#dfe9ff",
    ball2: "#7ea2ea",
    ball3: "#0b2f78",
    success: "#1f8f5f",
    warn: "#c58c1b",
    danger: "#d9534f",
  };

  const [activeTab, setActiveTab] = useState("final");

  const [openLoopAngle, setOpenLoopAngle] = useState(25);
  const [hysteresisSetpoint, setHysteresisSetpoint] = useState(20);
  const [hysteresisValue, setHysteresisValue] = useState(1.0);
  const [servoCenter, setServoCenter] = useState(25);

  const [setpointCm, setSetpointCm] = useState(20);
  const [kp, setKp] = useState(0.553532);
  const [ki, setKi] = useState(1.235294);
  const [kd, setKd] = useState(0.0);
  const [mode, setMode] = useState("PID");
  const [finalPerturbAngle, setFinalPerturbAngle] = useState(8);

  const [ballCm, setBallCm] = useState(20);
  const [beamAngleDeg, setBeamAngleDeg] = useState(0);
  const [time, setTime] = useState(0);
  const [controlOut, setControlOut] = useState(0);
  const [serialConnected, setSerialConnected] = useState(false);
  const [serialError, setSerialError] = useState("");
  const [results, setResults] = useState([]);
  const [lastArduinoMode, setLastArduinoMode] = useState("PID");
  const [isRunning, setIsRunning] = useState(false);
  const [graphData, setGraphData] = useState([]);
  const [showFinalExport, setShowFinalExport] = useState(false);

  const portRef = useRef(null);
  const readerRef = useRef(null);
  const writerRef = useRef(null);
  const keepReadingRef = useRef(false);
  const lastGraphSampleRef = useRef(0);
  const graphSvgRef = useRef(null);

  const activeTabRef = useRef(activeTab);
  const setpointRef = useRef(setpointCm);
  const hysteresisSetpointRef = useRef(hysteresisSetpoint);
  const servoCenterRef = useRef(servoCenter);

  useEffect(() => {
    activeTabRef.current = activeTab;
    setpointRef.current = setpointCm;
    hysteresisSetpointRef.current = hysteresisSetpoint;
    servoCenterRef.current = servoCenter;
  }, [activeTab, setpointCm, hysteresisSetpoint, servoCenter]);

  const setpointShown =
    activeTab === "segundo_corte" ? hysteresisSetpoint : setpointCm;

  const metrics = useMemo(() => {
    const reference =
      activeTab === "segundo_corte" ? hysteresisSetpoint : setpointCm;

    const error = reference - ballCm;

    const status =
      Math.abs(error) < 0.5
        ? "Cerca del objetivo"
        : Math.abs(error) < 2
        ? "Corrigiendo"
        : "Lejos del objetivo";

    return { error, status };
  }, [activeTab, hysteresisSetpoint, setpointCm, ballCm]);

  const sendToArduino = async (message) => {
    try {
      if (!writerRef.current) {
        setSerialError("No hay conexión serial activa.");
        return;
      }

      await writerRef.current.write(message + "\n");
    } catch (err) {
      setSerialError(`Error enviando al Arduino: ${err.message}`);
    }
  };

  const loadPI = async () => {
    setMode("PI");
    setKp(0.250366);
    setKi(1.106779);
    setKd(0.0);

    await sendToArduino("CTRL:PID");
    await sendToArduino("MODE:PI");
    await sendToArduino("KP:0.250366");
    await sendToArduino("KI:1.106779");
    await sendToArduino("KD:0.000000");

    setLastArduinoMode("PI MATLAB");
  };

  const loadPID = async () => {
    setMode("PID");
    setKp(0.553532);
    setKi(1.235294);
    setKd(0.0);

    await sendToArduino("CTRL:PID");
    await sendToArduino("MODE:PID");
    await sendToArduino("KP:0.553532");
    await sendToArduino("KI:1.235294");
    await sendToArduino("KD:0.000000");

    setLastArduinoMode("PID MATLAB");
  };

  const sendSecondCutParams = async () => {
    await sendToArduino("CTRL:SECOND");
    await sendToArduino(`SP:${hysteresisSetpoint.toFixed(2)}`);
    await sendToArduino(`HYS:${hysteresisValue.toFixed(2)}`);
    await sendToArduino(`SERVO_CENTER:${servoCenter.toFixed(2)}`);

    setLastArduinoMode("SECOND");
  };

  const sendOpenLoopCommand = async () => {
    await sendToArduino("CTRL:OPEN");
    await sendToArduino(`ANGLE:${openLoopAngle.toFixed(2)}`);

    setLastArduinoMode("OPEN");
  };

  const sendFinalParams = async () => {
    await sendToArduino("CTRL:PID");
    await sendToArduino(`SP:${setpointCm.toFixed(2)}`);
    await sendToArduino(`KP:${kp.toFixed(6)}`);
    await sendToArduino(`KI:${ki.toFixed(6)}`);
    await sendToArduino(`KD:${kd.toFixed(6)}`);
    await sendToArduino(`MODE:${mode}`);

    setLastArduinoMode(`${mode} MATLAB`);
  };

  const resetGraph = () => {
    setTime(0);
    setGraphData([]);
    lastGraphSampleRef.current = 0;
  };

  const downloadFinalCSV = () => {
    if (graphData.length === 0) return;

    const header = "tiempo_s,setpoint_cm,posicion_cm\n";

    const rows = graphData
      .map((p) => `${Number(p.t).toFixed(2)},${Number(p.sp).toFixed(2)},${Number(p.pos).toFixed(2)}`)
      .join("\n");

    const csv = header + rows;
    const blob = new Blob([csv], { type: "text/csv;charset=utf-8;" });
    const url = URL.createObjectURL(blob);

    const a = document.createElement("a");
    a.href = url;
    a.download = "datos_entrega_final_ball_and_beam.csv";
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);

    URL.revokeObjectURL(url);
  };

  const downloadGraphSVG = () => {
    if (!graphSvgRef.current) return;

    const serializer = new XMLSerializer();
    const svgString = serializer.serializeToString(graphSvgRef.current);

    const blob = new Blob([svgString], { type: "image/svg+xml;charset=utf-8;" });
    const url = URL.createObjectURL(blob);

    const a = document.createElement("a");
    a.href = url;
    a.download = "grafica_entrega_final_ball_and_beam.svg";
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);

    URL.revokeObjectURL(url);
  };

  const connectArduino = async () => {
    try {
      setSerialError("");

      if (!("serial" in navigator)) {
        setSerialError("Este navegador no soporta Web Serial. Usa Chrome o Edge.");
        return;
      }

      const port = await navigator.serial.requestPort();
      await port.open({ baudRate: 115200 });

      portRef.current = port;

      const encoder = new TextEncoderStream();
      encoder.readable.pipeTo(port.writable).catch(() => {});
      writerRef.current = encoder.writable.getWriter();

      const decoder = new TextDecoderStream();
      port.readable.pipeTo(decoder.writable).catch(() => {});
      const reader = decoder.readable.getReader();
      readerRef.current = reader;

      keepReadingRef.current = true;
      setSerialConnected(true);
      resetGraph();

      let buffer = "";
      let prevTime = performance.now();
      let elapsed = 0;

      while (keepReadingRef.current) {
        const { value, done } = await reader.read();

        if (done) break;
        if (!value) continue;

        buffer += value;

        const lines = buffer.split("\n");
        buffer = lines.pop() || "";

        for (const rawLine of lines) {
          const line = rawLine.trim();
          if (!line) continue;

          if (line === "RUN:1") {
            setIsRunning(true);
            elapsed = 0;
            resetGraph();
            prevTime = performance.now();
            continue;
          }

          if (line === "RUN:0") {
            setIsRunning(false);
            continue;
          }

          const parts = line.split(",");
          if (parts.length < 5) continue;

          const sensorCm = parseFloat(parts[0]);
          const posViga = parseFloat(parts[1]);
          const error = parseFloat(parts[2]);
          const out = parseFloat(parts[3]);
          const servo = parseFloat(parts[4]);

          if ([sensorCm, posViga, error, out, servo].some(Number.isNaN)) {
            continue;
          }

          const now = performance.now();
          const dt = (now - prevTime) / 1000;
          prevTime = now;
          elapsed += dt;

          const posClamped = clamp(posViga, MIN_CM, MAX_CM);

          const currentSetpoint =
            activeTabRef.current === "segundo_corte"
              ? hysteresisSetpointRef.current
              : setpointRef.current;

          setBallCm(posClamped);
          setControlOut(out);

          // Animación de la viga. Si visualmente se ve al revés, cambia el signo.
          setBeamAngleDeg((servo - servoCenterRef.current) * 0.8);

          setTime(elapsed);

          if (elapsed - lastGraphSampleRef.current >= 0.1) {
            lastGraphSampleRef.current = elapsed;

            setGraphData((prev) => {
              const nuevoDato = {
                t: Number(elapsed.toFixed(2)),
                pos: posClamped,
                sp: currentSetpoint,
              };

              const updated = [...prev, nuevoDato];
              return updated.filter((p) => elapsed - p.t <= 30);
            });
          }
        }
      }
    } catch (err) {
      setSerialError(`Error serial: ${err.message}`);
      setSerialConnected(false);
    }
  };

  const disconnectArduino = async () => {
    try {
      keepReadingRef.current = false;

      if (readerRef.current) {
        await readerRef.current.cancel().catch(() => {});
        readerRef.current.releaseLock();
        readerRef.current = null;
      }

      if (writerRef.current) {
        await writerRef.current.close().catch(() => {});
        writerRef.current.releaseLock();
        writerRef.current = null;
      }

      if (portRef.current) {
        await portRef.current.close().catch(() => {});
        portRef.current = null;
      }

      setSerialConnected(false);
      setIsRunning(false);
    } catch (err) {
      setSerialError(`Error al desconectar: ${err.message}`);
    }
  };

  const saveCurrentResult = () => {
    const isSecond = activeTab === "segundo_corte";
    const reference = isSecond ? hysteresisSetpoint : setpointCm;
    const finalError = Math.abs(reference - ballCm);

    const newRow = {
      id: Date.now(),
      entrega: isSecond ? "Segundo corte" : "Final",
      setpoint: reference.toFixed(2),
      extra: isSecond
        ? `Hys=${hysteresisValue.toFixed(2)} | Open=${openLoopAngle.toFixed(1)}°`
        : `Kp=${kp.toFixed(6)} Ki=${ki.toFixed(6)} Kd=${kd.toFixed(6)} | Pert=${finalPerturbAngle.toFixed(1)}°`,
      mode: isSecond ? lastArduinoMode : mode,
      finalTime: Number(time).toFixed(2),
      finalError: Number(finalError).toFixed(2),
    };

    setResults((prev) => [newRow, ...prev]);
  };

  const metricCard = (title, value, subtitle) => (
    <div
      style={{
        background: colors.panel,
        border: `1px solid ${colors.line}`,
        borderRadius: 16,
        padding: 16,
        boxShadow: "0 8px 20px rgba(11,47,120,0.06)",
      }}
    >
      <div style={{ fontSize: 13, color: colors.textSoft, marginBottom: 8 }}>
        {title}
      </div>
      <div style={{ fontSize: 28, fontWeight: 700, color: colors.primaryDark }}>
        {value}
      </div>
      <div style={{ fontSize: 12, color: colors.textSoft, marginTop: 4 }}>
        {subtitle}
      </div>
    </div>
  );

  const width = 980;
  const centerX = width / 2;
  const beamPx = 680;
  const beamY = 270;
  const leftX = centerX - beamPx / 2;
  const ballRadius = 22;

  const relativePx = (ballCm / TRACK_CM) * beamPx - beamPx / 2;
  const setpointPx = (setpointShown / TRACK_CM) * beamPx - beamPx / 2;

  const statusColor =
    metrics.status === "Cerca del objetivo"
      ? colors.success
      : metrics.status === "Corrigiendo"
      ? colors.warn
      : colors.danger;

  const tabButton = (id, label) => (
    <button
      onClick={() => setActiveTab(id)}
      style={{
        background: activeTab === id ? colors.primary : colors.panelSoft,
        color: activeTab === id ? "white" : colors.primaryDark,
        border: `1px solid ${activeTab === id ? colors.primary : colors.line}`,
        borderRadius: 14,
        padding: "12px 18px",
        fontWeight: 700,
        cursor: "pointer",
      }}
    >
      {label}
    </button>
  );

  return (
    <div
      style={{
        minHeight: "100vh",
        background: `linear-gradient(180deg, ${colors.bg} 0%, #e8eef8 100%)`,
        padding: 24,
        fontFamily: "Arial, sans-serif",
        color: colors.text,
      }}
    >
      <div style={{ maxWidth: 1450, margin: "0 auto" }}>
        <div
          style={{
            background: `linear-gradient(135deg, ${colors.primaryDark} 0%, ${colors.primary} 60%, ${colors.primaryMid} 100%)`,
            color: "white",
            borderRadius: 24,
            padding: 28,
            boxShadow: "0 18px 40px rgba(11,47,120,0.22)",
            marginBottom: 20,
          }}
        >
          <div style={{ display: "flex", alignItems: "center", gap: 18, flexWrap: "wrap" }}>
            <img
              src="/logo-sabana.png"
              alt="Logo Universidad de La Sabana"
              style={{
                width: 82,
                height: "auto",
                background: "rgba(255,255,255,0.08)",
                padding: 10,
                borderRadius: 18,
                border: "1px solid rgba(255,255,255,0.18)",
              }}
            />

            <div>
              <h1 style={{ margin: 0, fontSize: 34 }}>Ball and Beam Dashboard</h1>
              <p style={{ margin: "8px 0 0 0", color: "#edf3ff" }}>
                Control con Arduino, MATLAB y descarga de datos
              </p>
            </div>
          </div>

          <div style={{ display: "flex", gap: 12, flexWrap: "wrap", marginTop: 16 }}>
            {tabButton("segundo_corte", "Entrega segundo corte")}
            {tabButton("final", "Entrega final")}
          </div>
        </div>

        <div
          style={{
            display: "grid",
            gridTemplateColumns: "repeat(auto-fit, minmax(190px, 1fr))",
            gap: 14,
            marginBottom: 20,
          }}
        >
          {metricCard("Posición de la bola", `${ballCm.toFixed(2)} cm`, "Ubicación actual")}
          {metricCard("Setpoint", `${setpointShown.toFixed(2)} cm`, "Referencia")}
          {metricCard("Error", `${metrics.error.toFixed(2)} cm`, "Diferencia")}
          {metricCard("Tiempo", `${time.toFixed(2)} s`, isRunning ? "Ensayo corriendo" : "Recibiendo datos")}
          {metricCard("Salida control", `${controlOut.toFixed(2)}`, activeTab === "segundo_corte" ? "Histéresis" : mode)}
        </div>

        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1.35fr 0.65fr",
            gap: 20,
            marginBottom: 20,
          }}
        >
          <div style={panelStyle(colors)}>
            <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 10, gap: 12, flexWrap: "wrap" }}>
              <div>
                <h3 style={{ margin: 0, color: colors.primaryDark }}>Visualización del sistema</h3>
                <div style={{ color: colors.textSoft, fontSize: 14, marginTop: 4 }}>
                  Recorrido lineal de 0 cm a 40 cm
                </div>
              </div>

              <div
                style={{
                  background: statusColor,
                  color: "white",
                  borderRadius: 999,
                  padding: "8px 14px",
                  fontSize: 13,
                  fontWeight: 700,
                }}
              >
                {metrics.status}
              </div>
            </div>

            <svg viewBox={`0 0 ${width} 500`} style={{ width: "100%" }}>
              <defs>
                <radialGradient id="ballGrad" cx="35%" cy="30%">
                  <stop offset="0%" stopColor={colors.ball1} />
                  <stop offset="65%" stopColor={colors.ball2} />
                  <stop offset="100%" stopColor={colors.ball3} />
                </radialGradient>

                <linearGradient id="beamGrad" x1="0%" x2="100%">
                  <stop offset="0%" stopColor={colors.beam1} />
                  <stop offset="50%" stopColor={colors.beam2} />
                  <stop offset="100%" stopColor={colors.beam1} />
                </linearGradient>

                <linearGradient id="baseGrad" x1="0%" x2="0%">
                  <stop offset="0%" stopColor="#d7e2f5" />
                  <stop offset="100%" stopColor="#b9c9e8" />
                </linearGradient>
              </defs>

              <rect x="0" y="0" width={width} height="500" rx="22" fill={colors.panelSoft} />

              <line x1="90" y1="425" x2="890" y2="425" stroke="#c7d4ea" strokeWidth="2" strokeDasharray="8 8" />

              <g transform={`translate(${centerX}, ${beamY}) rotate(${beamAngleDeg})`}>
                <rect x={-beamPx / 2} y={-11} width={beamPx} height={22} rx={11} fill="url(#beamGrad)" />
                <circle cx="0" cy="0" r="16" fill="#7388b3" />
                <line x1="0" y1="0" x2="0" y2="132" stroke="#9bb0d6" strokeWidth="6" />
                <circle cx={relativePx} cy={-ballRadius} r={ballRadius} fill="url(#ballGrad)" stroke={colors.primaryDark} strokeWidth="2" />
              </g>

              <polygon points={`${centerX - 70},405 ${centerX + 70},405 ${centerX},330`} fill="url(#baseGrad)" stroke="#9cb1d8" />

              <g transform={`translate(${centerX + setpointPx}, 128)`}>
                <line x1="0" y1="0" x2="0" y2="112" stroke={colors.primaryMid} strokeWidth="4" strokeDasharray="7 6" />
                <circle cx="0" cy="0" r="7" fill={colors.primaryMid} />
                <text x="0" y="-12" textAnchor="middle" fill={colors.primaryMid} fontSize="17" fontWeight="700">
                  SP
                </text>
              </g>

              <text x={leftX - 8} y="455" fill={colors.textSoft} fontSize="17" fontWeight="700">0 cm</text>
              <text x={leftX + beamPx - 24} y="455" fill={colors.textSoft} fontSize="17" fontWeight="700">40 cm</text>
            </svg>
          </div>

          <div style={{ display: "grid", gap: 18 }}>
            <div style={panelStyle(colors)}>
              <h3 style={{ marginTop: 0, color: colors.primaryDark }}>Conexión</h3>

              <div style={{ display: "flex", gap: 10, flexWrap: "wrap", marginBottom: 12 }}>
                <button onClick={connectArduino} style={mainBtn(serialConnected ? "#7aa3ff" : colors.primary)}>
                  {serialConnected ? "Arduino conectado" : "Conectar Arduino"}
                </button>

                <button onClick={disconnectArduino} style={outlineBtn(colors)}>
                  Desconectar
                </button>
              </div>

              {serialError && (
                <div
                  style={{
                    marginTop: 10,
                    padding: 10,
                    borderRadius: 10,
                    background: "#ffe8e8",
                    color: "#8b0000",
                    border: "1px solid #f2b4b4",
                    fontSize: 14,
                  }}
                >
                  {serialError}
                </div>
              )}
            </div>

            {activeTab === "segundo_corte" ? (
              <div style={panelStyle(colors)}>
                <h3 style={{ marginTop: 0, color: colors.primaryDark }}>Entrega segundo corte</h3>

                <ControlSlider label="Setpoint histéresis" value={hysteresisSetpoint} min={0} max={40} step={0.5} unit="cm" onChange={setHysteresisSetpoint} colors={colors} />
                <ControlSlider label="Histéresis" value={hysteresisValue} min={0.5} max={5} step={0.1} unit="cm" onChange={setHysteresisValue} colors={colors} />
                <ControlSlider label="Ángulo lazo abierto" value={openLoopAngle} min={0} max={50} step={1} unit="°" onChange={setOpenLoopAngle} colors={colors} />
                <ControlSlider label="Servo centro" value={servoCenter} min={0} max={50} step={1} unit="°" onChange={setServoCenter} colors={colors} />

                <ButtonRow>
                  <ActionButton onClick={sendSecondCutParams} color={colors.primary}>Enviar histéresis</ActionButton>
                  <ActionButton onClick={sendOpenLoopCommand} color={colors.primaryMid}>Mover lazo abierto</ActionButton>
                  <ActionButton
                    onClick={async () => {
                      setIsRunning(true);
                      setShowFinalExport(false);
                      resetGraph();
                      await sendSecondCutParams();
                      await sendToArduino("START");
                    }}
                    color={colors.success}
                  >
                    START
                  </ActionButton>
                  <ActionButton
                    onClick={async () => {
                      setIsRunning(false);
                      await sendToArduino("STOP");
                    }}
                    color={colors.danger}
                  >
                    STOP
                  </ActionButton>
                  <ActionButton onClick={saveCurrentResult} color={colors.panelSoft} textColor={colors.primaryDark} border={colors.line}>
                    Guardar ensayo
                  </ActionButton>
                </ButtonRow>
              </div>
            ) : (
              <div style={panelStyle(colors)}>
                <h3 style={{ marginTop: 0, color: colors.primaryDark }}>Entrega final</h3>

                <ControlSlider label="Setpoint" value={setpointCm} min={0} max={40} step={0.5} unit="cm" onChange={setSetpointCm} colors={colors} />

                <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 10, marginBottom: 14 }}>
                  <button onClick={loadPI} style={mode === "PI" ? activeSmallBtn(colors) : inactiveSmallBtn(colors)}>
                    PI MATLAB
                  </button>
                  <button onClick={loadPID} style={mode === "PID" ? activeSmallBtn(colors) : inactiveSmallBtn(colors)}>
                    PID MATLAB
                  </button>
                </div>

                <ControlSlider label="Kp" value={kp} min={0} max={3} step={0.000001} unit="" onChange={setKp} colors={colors} decimals={6} />
                <ControlSlider label="Ki" value={ki} min={0} max={3} step={0.000001} unit="" onChange={setKi} colors={colors} decimals={6} />
                <ControlSlider label="Kd" value={kd} min={0} max={3} step={0.000001} unit="" onChange={setKd} colors={colors} decimals={6} />
                <ControlSlider label="Perturbación" value={finalPerturbAngle} min={1} max={20} step={0.5} unit="°" onChange={setFinalPerturbAngle} colors={colors} />

                <ButtonRow>
                  <ActionButton onClick={sendFinalParams} color={colors.primary}>Enviar control</ActionButton>
                  <ActionButton
                    onClick={async () => {
                      await sendToArduino(`PERT:${finalPerturbAngle.toFixed(2)}`);
                      await sendToArduino("TRIGGER_PERT");
                    }}
                    color={colors.primaryMid}
                  >
                    Perturbación
                  </ActionButton>
                  <ActionButton
                    onClick={async () => {
                      setIsRunning(true);
                      setShowFinalExport(false);
                      resetGraph();
                      await sendFinalParams();
                      await sendToArduino("START");
                    }}
                    color={colors.success}
                  >
                    START
                  </ActionButton>
                  <ActionButton
                    onClick={async () => {
                      setIsRunning(false);
                      await sendToArduino("STOP");
                      setShowFinalExport(true);
                    }}
                    color={colors.danger}
                  >
                    STOP
                  </ActionButton>
                  <ActionButton onClick={saveCurrentResult} color={colors.panelSoft} textColor={colors.primaryDark} border={colors.line}>
                    Guardar ensayo
                  </ActionButton>
                </ButtonRow>
              </div>
            )}
          </div>
        </div>

        <RealTimeChart data={graphData} colors={colors} svgRef={graphSvgRef} />

        {activeTab === "final" && showFinalExport && graphData.length > 0 && (
          <div
            style={{
              background: colors.panel,
              borderRadius: 18,
              padding: 18,
              border: `1px solid ${colors.line}`,
              marginBottom: 20,
              display: "flex",
              gap: 12,
              flexWrap: "wrap",
            }}
          >
            <button onClick={downloadGraphSVG} style={mainBtn(colors.primary)}>
              Descargar gráfica SVG
            </button>

            <button onClick={downloadFinalCSV} style={mainBtn(colors.success)}>
              Descargar datos CSV
            </button>
          </div>
        )}

        <div style={panelStyle(colors)}>
          <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 14 }}>
            <h3 style={{ margin: 0, color: colors.primaryDark }}>Tabla de resultados</h3>

            <button onClick={() => setResults([])} style={outlineBtn(colors)}>
              Limpiar tabla
            </button>
          </div>

          <div style={{ overflowX: "auto" }}>
            <table style={{ width: "100%", borderCollapse: "collapse", minWidth: 900 }}>
              <thead>
                <tr style={{ background: "#f1f5fc" }}>
                  {["Entrega", "Setpoint", "Extra", "Modo", "Tiempo final", "Error final"].map((header) => (
                    <th
                      key={header}
                      style={{
                        border: `1px solid ${colors.line}`,
                        padding: 12,
                        textAlign: "center",
                        color: colors.primaryDark,
                        fontSize: 14,
                      }}
                    >
                      {header}
                    </th>
                  ))}
                </tr>
              </thead>

              <tbody>
                {results.length === 0 ? (
                  <tr>
                    <td
                      colSpan={6}
                      style={{
                        border: `1px solid ${colors.line}`,
                        padding: 18,
                        textAlign: "center",
                        color: colors.textSoft,
                      }}
                    >
                      Aún no hay ensayos guardados.
                    </td>
                  </tr>
                ) : (
                  results.map((row) => (
                    <tr key={row.id}>
                      <td style={tdStyle(colors)}>{row.entrega}</td>
                      <td style={tdStyle(colors)}>{row.setpoint}</td>
                      <td style={tdStyle(colors)}>{row.extra}</td>
                      <td style={tdStyle(colors)}>{row.mode}</td>
                      <td style={tdStyle(colors)}>{row.finalTime}</td>
                      <td style={tdStyle(colors)}>{row.finalError}</td>
                    </tr>
                  ))
                )}
              </tbody>
            </table>
          </div>
        </div>
      </div>
    </div>
  );
}

function RealTimeChart({ data, colors, svgRef }) {
  const width = 980;
  const height = 320;
  const padding = 50;

  const maxT = data.length > 0 ? data[data.length - 1].t : 30;
  const minT = Math.max(0, maxT - 30);

  const xScale = (t) => padding + ((t - minT) / 30) * (width - 2 * padding);
  const yScale = (y) => height - padding - (y / 40) * (height - 2 * padding);

  const posPath = data
    .map((p, i) => `${i === 0 ? "M" : "L"} ${xScale(p.t)} ${yScale(p.pos)}`)
    .join(" ");

  const spPath = data
    .map((p, i) => `${i === 0 ? "M" : "L"} ${xScale(p.t)} ${yScale(p.sp)}`)
    .join(" ");

  return (
    <div style={panelStyle(colors)}>
      <h3 style={{ marginTop: 0, color: colors.primaryDark }}>Gráfica en tiempo real</h3>

      <div style={{ color: colors.textSoft, fontSize: 14, marginBottom: 10 }}>
        Posición de la bola vs setpoint. Datos cada 0.1 s.
      </div>

      <svg ref={svgRef} viewBox={`0 0 ${width} ${height}`} style={{ width: "100%" }}>
        <rect x="0" y="0" width={width} height={height} rx="16" fill={colors.panelSoft} />

        <line x1={padding} y1={height - padding} x2={width - padding} y2={height - padding} stroke={colors.line} strokeWidth="2" />
        <line x1={padding} y1={padding} x2={padding} y2={height - padding} stroke={colors.line} strokeWidth="2" />

        {[0, 10, 20, 30, 40].map((y) => (
          <g key={y}>
            <line x1={padding} y1={yScale(y)} x2={width - padding} y2={yScale(y)} stroke="#d8e1f0" strokeDasharray="6 6" />
            <text x={12} y={yScale(y) + 5} fontSize="13" fill={colors.textSoft}>
              {y} cm
            </text>
          </g>
        ))}

        <path d={spPath} fill="none" stroke="#1f8f5f" strokeWidth="3" strokeDasharray="8 6" />
        <path d={posPath} fill="none" stroke={colors.primary} strokeWidth="4" />

        <text x={padding} y={height - 12} fontSize="13" fill={colors.textSoft}>
          {minT.toFixed(1)} s
        </text>

        <text x={width - padding - 45} y={height - 12} fontSize="13" fill={colors.textSoft}>
          {maxT.toFixed(1)} s
        </text>

        <circle cx={width - 230} cy="30" r="6" fill={colors.primary} />
        <text x={width - 215} y="35" fontSize="14" fill={colors.text}>
          Posición
        </text>

        <circle cx={width - 120} cy="30" r="6" fill="#1f8f5f" />
        <text x={width - 105} y="35" fontSize="14" fill={colors.text}>
          Setpoint
        </text>
      </svg>
    </div>
  );
}

function ControlSlider({
  label,
  value,
  min,
  max,
  step,
  unit,
  onChange,
  colors,
  decimals = 2,
}) {
  return (
    <div style={{ marginBottom: 14 }}>
      <label style={{ display: "block", marginBottom: 6, color: colors.textSoft }}>
        {label}:{" "}
        <strong style={{ color: colors.primaryDark }}>
          {Number(value).toFixed(decimals)}
          {unit}
        </strong>
      </label>

      <input
        type="range"
        min={min}
        max={max}
        step={step}
        value={value}
        onChange={(e) => onChange(Number(e.target.value))}
        style={{ width: "100%", accentColor: colors.primary }}
      />
    </div>
  );
}

function ButtonRow({ children }) {
  return (
    <div style={{ display: "flex", gap: 10, flexWrap: "wrap", marginBottom: 12 }}>
      {children}
    </div>
  );
}

function ActionButton({
  children,
  onClick,
  color,
  textColor = "white",
  border = null,
}) {
  return (
    <button
      onClick={onClick}
      style={{
        background: color,
        color: textColor,
        border: border ? `1px solid ${border}` : "none",
        borderRadius: 12,
        padding: "12px 18px",
        cursor: "pointer",
        fontWeight: 700,
      }}
    >
      {children}
    </button>
  );
}

const panelStyle = (colors) => ({
  background: colors.panel,
  borderRadius: 22,
  padding: 22,
  boxShadow: "0 12px 28px rgba(11,47,120,0.08)",
  border: `1px solid ${colors.line}`,
  marginBottom: 20,
});

const tdStyle = (colors) => ({
  border: `1px solid ${colors.line}`,
  padding: 12,
  textAlign: "center",
});

const activeSmallBtn = (colors) => ({
  background: colors.primary,
  color: "white",
  border: `1px solid ${colors.primary}`,
  borderRadius: 12,
  padding: "12px 10px",
  fontWeight: 700,
  cursor: "pointer",
});

const inactiveSmallBtn = (colors) => ({
  background: colors.panelSoft,
  color: colors.primaryDark,
  border: `1px solid ${colors.line}`,
  borderRadius: 12,
  padding: "12px 10px",
  fontWeight: 700,
  cursor: "pointer",
});

const mainBtn = (color) => ({
  background: color,
  color: "white",
  border: "none",
  borderRadius: 12,
  padding: "12px 18px",
  cursor: "pointer",
  fontWeight: 700,
});

const outlineBtn = (colors) => ({
  background: colors.panelSoft,
  color: colors.primaryDark,
  border: `1px solid ${colors.line}`,
  borderRadius: 12,
  padding: "12px 18px",
  cursor: "pointer",
  fontWeight: 700,
});