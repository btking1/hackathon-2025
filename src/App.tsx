import { useState } from "react";
import { Sliders } from "./components/sliders";
import "./App.css";
import { motion, AnimatePresence } from "motion/react";

const sliderCount = 5;
const sliders: number[] = [];
for (let i = 0; i <= sliderCount; i++) {
  sliders.push(i);
}

function App() {
  const [isVisible, setVisibility] = useState(true);

  return (
    <>
      <div className="main">
        <AnimatePresence initial={false}>
          {isVisible ? (
            <motion.div
              initial={{ opacity: 0, scale: 0 }}
              animate={{ opacity: 1, scale: 1 }}
              exit={{ opacity: 0, scale: 0 }}
              key="box"
              className="dashboard"
            >
              <div className="parent-container">
                <>
                  {sliders.map((slider) => {
                    return (
                      <Sliders key={slider} sliderIndex={slider as number} />
                    );
                  })}
                </>

                <button
                  className="exit-button"
                  onClick={() => {
                    setVisibility(false);
                  }}
                >
                  X
                </button>
              </div>
            </motion.div>
          ) : null}
          {isVisible ? null : (
            <button
              className="open-button"
              onClick={() => {
                setVisibility(true);
              }}
            >
              open
            </button>
          )}
        </AnimatePresence>
        {/*<AnimatePresence initial={false}>
          {isVisible ? (
            <motion.div
              initial={{ opacity: 0, scale: 0 }}
              animate={{ opacity: 1, scale: 1 }}
              exit={{ opacity: 0, scale: 0 }}
              key="box"
              className="dashboard"
            >
              <div className="parent-container">
                <>
                  {sliders.map((slider) => {
                    return (
                      <Sliders key={slider} sliderIndex={slider as number} />
                    );
                  })}
                </>

                <button
                  className="exit-button"
                  onClick={() => {
                    setVisibility(false);
                  }}
                >
                  X
                </button>
              </div>
            </motion.div>
          ) : null}
          {isVisible ? null : (
            <button
              className="open-button"
              onClick={() => {
                setVisibility(true);
              }}
            >
              open
            </button>
          )}
        </AnimatePresence>*/}
      </div>
    </>
  );
}

export default App;
