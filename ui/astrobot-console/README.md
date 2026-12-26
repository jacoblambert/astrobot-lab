# Astrobot Console

Web Ops console (Vite + React) for a running mission. The backend is `astrobot_ui_backend`
(FastAPI + WebSocket, read-only apart from teleop goals); its API is in
[BACKEND_CONTRACT.md](BACKEND_CONTRACT.md).

```bash
scripts/run_mission.sh 42 explore_radius --console   # --camera adds the simulator's front camera
cd ui/astrobot-console && npm install && npm run dev
```

Open http://localhost:5173. Vite proxies `/api` and `/ws` to `127.0.0.1:8080`; set
`ASTROBOT_BACKEND=http://<host>:8080` for a backend on another machine.

- **Layers**: Cost (`terrain/global_costmap`), Explored (`terrain/exploration_map`), Local (Nav2's
  6 m window), Grid (mission cells: visited / seen / unseen), water, ground truth.
- **Overlays**: GT rocks and pose, SLAM trail, Nav2 plan, goal and candidates, the mission disc.
- **Panels**: localization supervisor, terrain node, robot (SLAM error against GT), camera, event log.
- **Teleop**: with the `teleop_click` mission, tick *Teleop click* and click the map to send a goal.
- Views are bookmarkable: `?layer=explore&view=follow&rocks=1&gt=1`.
