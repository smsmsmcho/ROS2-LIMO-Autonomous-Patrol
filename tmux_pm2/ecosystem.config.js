const os = require("os");
const path = require("path");

const home = os.homedir();
const user = os.userInfo().username;

module.exports = {
  apps: [
    {
      name: "limo-autodrive",
      script: path.join(home, "limo_scripts", "limo_supervisor.sh"),
      interpreter: "/bin/bash",
      cwd: home,
      exec_mode: "fork",
      instances: 1,
      autorestart: true,
      watch: false,
      restart_delay: 5000,
      min_uptime: "30s",
      max_restarts: 20,
      time: true,
      
      out_file: path.join(home, "limo_logs", "limo-out.log"),
      error_file: path.join(home, "limo_logs", "limo-error.log"),
      
      env: {
        HOME: home,
        USER: user,
      }
    }
  ]
};
