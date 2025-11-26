import { useState } from "react";
import { runSimulation } from "../../backend/index.ts";

interface SliderInfo {
  // value: number;
  sliderIndex: number;
  // sliderChange(value: number): void;
}
const sliderType = ["x", "y", "z", "roll", "pitch", "yaw"];

function Sliders({ sliderIndex }: SliderInfo) {
  const [value, setValue] = useState(0);
  return (
    <>
      <div className={`container-${sliderIndex}`}>
        <div
          style={{
            display: "flex",
            justifyContent: "space-around",
            width: "100%",
            padding: "10px",
            overflow: "hidden",
            // alignItems: "space-evenly",
          }}
        >
          <h2>{sliderType[sliderIndex] + ": "}</h2>
          <h2>{value}</h2>
        </div>

        <input
          type="range"
          min="0"
          max="100"
          value={value}
          onChange={(e) => {
            setValue(parseInt(e.target.value));
            runSimulation(sliderIndex, parseInt(e.target.value));
          }}
        ></input>
      </div>
    </>
  );
}

export { Sliders };
