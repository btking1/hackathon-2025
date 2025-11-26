window.addEventListener("gamepadconnected", () => {
  console.log("controller connected");
  controllerLogic();
});

function controllerLogic() {
  const controllers = navigator.getGamepads();

  // console.log(controllers[0].axes[0]);
  // console.log(controllers[0].axes[1]);

  if (controllers.length > 0) {
    window.requestAnimationFrame(controllerLogic);
  }
}
