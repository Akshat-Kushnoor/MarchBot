const express = require('express');
const cors = require('cors');
const bodyParser = require('body-parser');
const fs = require('fs');
const path = require('path');

const app = express();
const PORT = 3000;

app.use(cors());
app.use(bodyParser.json());

// Load maze solver service
const { MazeSolver } = require('./services/mazeSolver');
const solver = new MazeSolver();

// API Routes

// POST /update - Receive robot update
app.post('/update', (req, res) => {
  const { move, timestamp, sensor, position_estimate } = req.body;
  
  if (!move || timestamp === undefined) {
    return res.status(400).json({ error: 'Missing required fields' });
  }
  
  console.log(`[UPDATE] Move: ${move}, Step: ${position_estimate}, Time: ${timestamp}`);
  console.log(`  Sensors: [${sensor.join(', ')}]`);
  
  // Update maze solver with new data
  solver.processMove(move, sensor, position_estimate);
  
  res.json({ success: true });
});

// GET /getNextMove - Get next recommended move
app.get('/getNextMove', (req, res) => {
  const action = solver.getNextMove();
  
  console.log(`[GETNEXT] Returning action: ${action}`);
  
  res.json({ action });
});

// GET /status - Get current maze state
app.get('/status', (req, res) => {
  const state = solver.getState();
  
  res.json(state);
});

// GET /reset - Reset maze state
app.get('/reset', (req, res) => {
  solver.reset();
  
  res.json({ success: true, message: 'Maze state reset' });
});

// Save state periodically
setInterval(() => {
  solver.saveState();
}, 30000);

// Graceful shutdown
process.on('SIGINT', () => {
  console.log('\nShutting down...');
  solver.saveState();
  process.exit(0);
});

// Start server
app.listen(PORT, () => {
  console.log(`Maze Robot Server running on port ${PORT}`);
  console.log(`Endpoints:`);
  console.log(`  POST /update       - Receive robot update`);
  console.log(`  GET  /getNextMove  - Get next move`);
  console.log(`  GET  /status       - Get maze state`);
  console.log(`  GET  /reset       - Reset maze`);
});