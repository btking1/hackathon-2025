async function runSimulation(sliderIndex: number, sliderValue: number) {
  const res = await fetch("http://127.0.0.1:5000/simulate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    mode: "cors",
    body: JSON.stringify({
      slider_index: sliderIndex,
      slider_value: sliderValue,
    }),
  });

  const data = await res.json();
  console.log(data);
}
async function controllerData(xAxes: number, yAxes: number) {
  const res = await fetch("http://127.0.0.1:5000/simulate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    mode: "cors",
    body: JSON.stringify({
      slider_index: xAxes,
      slider_value: yAxes,
    }),
  });

  const data = await res.json();
  console.log(data);
}
export { runSimulation, controllerData };
