const fs = require('fs');
const path = require('path');

const STATE_FILE = path.join(__dirname, 'map', 'state.json');

class MazeSolver {
  constructor() {
    this.junctions = [];
    this.edges = [];
    this.pathHistory = [];
    this.optimizedPath = [];
    this.currentPosition = { x: 0, y: 0, facing: 'N' };
    this.visitedJunctions = new Set();
    this.stepCount = 0;
    
    this.loadState();
  }
  
  loadState() {
    try {
      if (fs.existsSync(STATE_FILE)) {
        const data = fs.readFileSync(STATE_FILE, 'utf8');
        const state = JSON.parse(data);
        
        this.junctions = state.junctions || [];
        this.edges = state.edges || [];
        this.pathHistory = state.pathHistory || [];
        this.optimizedPath = state.optimizedPath || [];
        this.currentPosition = state.currentPosition || { x: 0, y: 0, facing: 'N' };
        
        console.log('Maze state loaded');
      } else {
        this.initializeDemo();
      }
    } catch (err) {
      console.log('Could not load state, initializing demo');
      this.initializeDemo();
    }
  }
  
  initializeDemo() {
    this.junctions = [
      { id: 0, x: 0, y: 0, visited: true, paths: ['N', 'E', 'S', 'W'] },
      { id: 1, x: 1, y: 0, visited: false, paths: ['W', 'E'] },
      { id: 2, x: 2, y: 0, visited: false, paths: ['W', 'E', 'S'] },
      { id: 3, x: 0, y: 1, visited: false, paths: ['N', 'S', 'E'] },
      { id: 4, x: 1, y: 1, visited: false, paths: ['N', 'E', 'S', 'W'] },
      { id: 5, x: 2, y: 1, visited: false, paths: ['N', 'W'] }
    ];
    
    this.edges = [
      { from: 0, to: 1, direction: 'E' },
      { from: 1, to: 2, direction: 'E' },
      { from: 2, to: 5, direction: 'S' },
      { from: 0, to: 3, direction: 'S' },
      { from: 3, to: 4, direction: 'E' },
      { from: 4, to: 5, direction: 'E' },
      { from: 3, to: 3, direction: 'S', loop: true }
    ];
    
    this.pathHistory = [];
    this.optimizedPath = [];
    this.currentPosition = { x: 0, y: 0, facing: 'N' };
    
    console.log('Demo maze initialized');
  }
  
  saveState() {
    try {
      const mapDir = path.join(__dirname, 'map');
      if (!fs.existsSync(mapDir)) {
        fs.mkdirSync(mapDir, { recursive: true });
      }
      
      const state = {
        junctions: this.junctions,
        edges: this.edges,
        pathHistory: this.pathHistory,
        optimizedPath: this.optimizedPath,
        currentPosition: this.currentPosition
      };
      
      fs.writeFileSync(STATE_FILE, JSON.stringify(state, null, 2));
      console.log('Maze state saved');
    } catch (err) {
      console.error('Failed to save state:', err.message);
    }
  }
  
  processMove(move, sensor, positionEstimate) {
    this.stepCount = positionEstimate;
    
    this.pathHistory.push({
      move,
      sensor,
      timestamp: Date.now(),
      position: { ...this.currentPosition }
    });
    
    if (['L', 'R', 'S', 'B'].includes(move)) {
      this.updatePosition(move);
    }
    
    this.optimizePathHistory();
  }
  
  updatePosition(move) {
    const directions = ['N', 'E', 'S', 'W'];
    const facingIdx = directions.indexOf(this.currentPosition.facing);
    
    switch (move) {
      case 'L':
        this.currentPosition.facing = directions[(facingIdx + 3) % 4];
        break;
      case 'R':
        this.currentPosition.facing = directions[(facingIdx + 1) % 4];
        break;
      case 'S':
        this.moveForward();
        break;
      case 'B':
        this.currentPosition.facing = directions[(facingIdx + 2) % 4];
        this.moveForward();
        break;
    }
  }
  
  moveForward() {
    const { x, y, facing } = this.currentPosition;
    
    switch (facing) {
      case 'N':
        this.currentPosition.y += 1;
        break;
      case 'E':
        this.currentPosition.x += 1;
        break;
      case 'S':
        this.currentPosition.y -= 1;
        break;
      case 'W':
        this.currentPosition.x -= 1;
        break;
    }
  }
  
  getNextMove() {
    const availablePaths = this.getAvailablePaths();
    
    if (availablePaths.includes('L')) return 'L';
    if (availablePaths.includes('S')) return 'S';
    if (availablePaths.includes('R')) return 'R';
    
    return 'B';
  }
  
  getAvailablePaths() {
    const current = this.findCurrentJunction();
    
    if (!current) return ['S'];
    
    const paths = current.paths || [];
    const available = [];
    
    const facingIdx = this.getFacingIndex();
    const leftIdx = (facingIdx + 3) % 4;
    const straightIdx = facingIdx;
    const rightIdx = (facingIdx + 1) % 4;
    
    const directions = ['N', 'E', 'S', 'W'];
    
    if (paths.includes(directions[leftIdx])) available.push('L');
    if (paths.includes(directions[straightIdx])) available.push('S');
    if (paths.includes(directions[rightIdx])) available.push('R');
    
    return available;
  }
  
  getFacingIndex() {
    const dirs = ['N', 'E', 'S', 'W'];
    return dirs.indexOf(this.currentPosition.facing);
  }
  
  findCurrentJunction() {
    return this.junctions.find(
      j => j.x === this.currentPosition.x && j.y === this.currentPosition.y
    );
  }
  
  optimizePathHistory() {
    if (this.pathHistory.length < 3) return;
    
    const moves = this.pathHistory.map(p => p.move);
    
    for (let i = 0; i < moves.length - 2; i++) {
      if (moves[i] === 'L' && moves[i + 1] === 'B' && moves[i + 2] === 'R') {
        this.pathHistory.splice(i, 3);
        console.log('Optimized: L+B+R');
        return;
      }
      
      if (moves[i] === 'R' && moves[i + 1] === 'B' && moves[i + 2] === 'L') {
        this.pathHistory.splice(i, 3);
        console.log('Optimized: R+B+L');
        return;
      }
    }
  }
  
  getState() {
    return {
      junctions: this.junctions,
      edges: this.edges,
      currentPosition: this.currentPosition,
      stepCount: this.stepCount,
      pathLength: this.pathHistory.length
    };
  }
  
  reset() {
    this.pathHistory = [];
    this.optimizedPath = [];
    this.currentPosition = { x: 0, y: 0, facing: 'N' };
    this.stepCount = 0;
    this.visitedJunctions.clear();
    
    this.junctions.forEach(j => j.visited = false);
    if (this.junctions[0]) this.junctions[0].visited = true;
    
    this.saveState();
  }
}

module.exports = { MazeSolver };