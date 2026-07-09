#include <cstring>
#include "web_video_server/template_cache.h"
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iostream>

namespace web_video_server {

// ── Built-in templates (always available, even without www/ directory) ──

static const char* kDashboardHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Robot Dashboard</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', 'PingFang SC', 'Microsoft YaHei', Arial, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.particles { position: fixed; top: 0; left: 0; width: 100%; height: 100%; pointer-events: none; z-index: 0; overflow: hidden; }
.particle { position: absolute; background: rgba(58, 134, 255, 0.6); border-radius: 50%; animation: float 8s infinite ease-in-out; }
@keyframes float { 0%, 100% { transform: translateY(0) scale(1); opacity: 0.6; } 50% { transform: translateY(-100px) scale(1.5); opacity: 0.3; } }
.glow-effect { position: fixed; top: 50%; left: 50%; transform: translate(-50%, -50%); width: 800px; height: 800px; background: radial-gradient(circle, rgba(58, 134, 255, 0.1) 0%, transparent 70%); pointer-events: none; z-index: 0; }
.container { max-width: 1400px; margin: 0 auto; position: relative; z-index: 1; }
h1 { font-size: 36px; font-weight: 800; text-align: center; margin-bottom: 30px; background: linear-gradient(90deg, #3a86ff, #8338ec, #3a86ff); -webkit-background-clip: text; -webkit-text-fill-color: transparent; background-size: 200% auto; animation: shine 3s linear infinite; text-shadow: 0 0 30px rgba(58, 134, 255, 0.3); }
@keyframes shine { to { background-position: 200% center; } }
.dashboard-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 35px; padding: 20px 30px; background: rgba(22, 33, 62, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.2); }
.status-bar { display: flex; align-items: center; gap: 20px; }
.status-item { display: flex; align-items: center; gap: 10px; padding: 10px 16px; background: rgba(58, 134, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.2); border-radius: 20px; transition: all 0.3s ease; }
.status-item:hover { background: rgba(58, 134, 255, 0.15); border-color: rgba(58, 134, 255, 0.4); }
.status-dot { width: 10px; height: 10px; border-radius: 50%; animation: pulse 2s infinite; }
@keyframes pulse { 0%, 100% { box-shadow: 0 0 0 0 rgba(6, 214, 160, 0.7); } 50% { box-shadow: 0 0 0 8px rgba(6, 214, 160, 0); } }
.status-dot.online { background: #06d6a0; }
.status-dot.offline { background: #ff6b6b; }
.voltage-display { font-size: 16px; font-weight: bold; color: #06d6a0; }
.dashboard-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 24px; }
.section-header { grid-column: 1 / -1; padding: 12px 20px; background: rgba(58, 134, 255, 0.08); border-left: 4px solid #3a86ff; border-radius: 0 8px 8px 0; margin-bottom: 8px; }
.section-header h2 { font-size: 24px; font-weight: 700; margin: 0; background: linear-gradient(90deg, #3a86ff, #8338ec, #3a86ff); -webkit-background-clip: text; -webkit-text-fill-color: transparent; background-size: 200% auto; animation: shine 3s linear infinite; }
.dashboard-card { background: rgba(22, 33, 62, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.2); border-radius: 12px; overflow: hidden; height: 100%; display: flex; flex-direction: column; transition: all 0.3s ease; }
.dashboard-card.camera-card { border-color: rgba(0, 188, 212, 0.3); }
.dashboard-card.camera-card .card-header { background: rgba(0, 188, 212, 0.1); border-bottom-color: rgba(0, 188, 212, 0.3); }
.dashboard-card.control-card { border-color: rgba(156, 39, 176, 0.3); }
.dashboard-card.control-card .card-header { background: rgba(156, 39, 176, 0.1); border-bottom-color: rgba(156, 39, 176, 0.3); }
.dashboard-card.system-card { border-color: rgba(255, 152, 0, 0.3); }
.dashboard-card.system-card .card-header { background: rgba(255, 152, 0, 0.1); border-bottom-color: rgba(255, 152, 0, 0.3); }
.dashboard-card-link { text-decoration: none; color: inherit; display: block; cursor: pointer; height: 100%; }
.dashboard-card-link:hover .dashboard-card { transform: translateY(-4px); box-shadow: 0 12px 35px rgba(58, 134, 255, 0.25); border-color: rgba(58, 134, 255, 0.5); }
.dashboard-card-link:hover .dashboard-card.camera-card { box-shadow: 0 12px 35px rgba(0, 188, 212, 0.25); border-color: rgba(0, 188, 212, 0.5); }
.dashboard-card-link:hover .dashboard-card.control-card { box-shadow: 0 12px 35px rgba(156, 39, 176, 0.25); border-color: rgba(156, 39, 176, 0.5); }
.card-header { padding: 24px; text-align: center; border-bottom: 1px solid rgba(58, 134, 255, 0.2); flex: 1; display: flex; flex-direction: column; justify-content: center; min-height: 150px; }
.card-body { padding: 24px; }
.btn { display: block; width: 100%; padding: 12px; margin-bottom: 10px; border: 1px solid #3a86ff; border-radius: 8px; font-size: 14px; font-weight: bold; text-decoration: none; text-align: center; background: rgba(58, 134, 255, 0.1); color: #e0e0ff; position: relative; overflow: hidden; transition: all 0.3s ease; }
.btn:hover { background: rgba(58, 134, 255, 0.2); transform: translateY(-2px); box-shadow: 0 4px 15px rgba(58, 134, 255, 0.3); }
.btn-primary { border-color: #06d6a0; background: rgba(6, 214, 160, 0.1); }
.btn-primary:hover { background: rgba(6, 214, 160, 0.2); box-shadow: 0 4px 15px rgba(6, 214, 160, 0.3); }
.btn-danger { border-color: #f44336; background: rgba(244, 67, 54, 0.1); }
.btn-danger:hover { background: rgba(244, 67, 54, 0.2); box-shadow: 0 4px 15px rgba(244, 67, 54, 0.3); }
.btn-secondary { border-color: #aaa; background: rgba(170, 170, 170, 0.1); }
.btn-secondary:hover { background: rgba(170, 170, 170, 0.2); }
.btn-warning { border-color: #ffc107; background: rgba(255, 193, 7, 0.1); }
.btn-warning:hover { background: rgba(255, 193, 7, 0.2); }
.btn-control { border-color: #9c27b0; background: rgba(156, 39, 176, 0.1); }
.btn-control:hover { background: rgba(156, 39, 176, 0.2); }
.ripple { position: absolute; border-radius: 50%; background: rgba(255, 255, 255, 0.4); transform: scale(0); animation: ripple-animation 0.6s linear; pointer-events: none; }
@keyframes ripple-animation { to { transform: scale(4); opacity: 0; } }
.card-title { margin: 0 0 10px 0; font-size: 20px; font-weight: 700; color: #e0e0ff; }
.card-subtitle { margin: 0; font-size: 13px; color: #aaa; line-height: 1.5; }
.card-icon { font-size: 42px; margin-bottom: 12px; filter: drop-shadow(0 4px 8px rgba(0,0,0,0.3)); }
.footer { margin-top: 40px; text-align: center; padding: 20px; color: #666; font-size: 13px; background: rgba(22, 33, 62, 0.5); border-radius: 8px; }
.system-control-item { display: flex; align-items: center; padding: 14px 0; border-bottom: 1px solid rgba(255, 152, 0, 0.15); }
.system-control-item:last-of-type { border-bottom: none; }
.control-label { font-size: 14px; color: #e0e0ff; flex: 1; font-weight: 500; }
.switch { position: relative; display: inline-block; width: 52px; height: 28px; }
.switch input { opacity: 0; width: 0; height: 0; }
.slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0; background: #333; border-radius: 14px; transition: all 0.3s ease; }
.slider:before { position: absolute; content: ''; height: 20px; width: 20px; left: 4px; bottom: 4px; background: #e0e0ff; border-radius: 50%; transition: all 0.3s ease; }
input:checked + .slider { background: #06d6a0; box-shadow: 0 0 15px rgba(6, 214, 160, 0.5); }
input:checked + .slider:before { transform: translateX(24px); }
.system-status { margin-top: 16px; padding: 12px; background: rgba(26, 26, 46, 0.8); border: 1px solid rgba(255, 152, 0, 0.3); border-radius: 8px; font-size: 13px; color: #aaa; text-align: center; transition: all 0.3s ease; }
@media (max-width: 768px) { .dashboard-grid { grid-template-columns: 1fr; } .dashboard-header { flex-direction: column; gap: 15px; text-align: center; } .status-bar { flex-wrap: wrap; justify-content: center; } }
</style>
</head>
<body>
<div class="particles" id="particles"></div>
<div class="glow-effect"></div>
<div class="container">
<div class="dashboard-header">
<h1>🤖 Robot Control Dashboard</h1>
<div class="header-right">
<div class="status-bar">
<div class="status-item"><span class="status-dot online"></span><span style="font-size: 14px;">System Online</span></div>
<div class="status-item voltage-display" id="voltage-display"><span>🔋 </span><span>--V</span></div>
</div>
</div>
</div>
<div class="dashboard-grid">
<div class="section-header"><h2>🎥 Visualization</h2></div>
<a href="/stream_viewer?topic=/camera/color/image_raw&type=mjpeg" class="dashboard-card-link">
<div class="dashboard-card camera-card">
<div class="card-header">
<div class="card-icon">📷</div>
<h3 class="card-title">Color Camera</h3>
</div>
</div>
</a>
<a href="/stream_viewer?topic=/track_people/image_raw&type=mjpeg" class="dashboard-card-link">
<div class="dashboard-card camera-card">
<div class="card-header">
<div class="card-icon">👤</div>
<h3 class="card-title">People Tracker</h3>
</div>
</div>
</a>
<a href="/fall_images" class="dashboard-card-link">
<div class="dashboard-card camera-card">
<div class="card-header">
<div class="card-icon">⚠️</div>
<h3 class="card-title">Fall Detection</h3>
</div>
</div>
</a>
<a href="/map_viewer" class="dashboard-card-link">
<div class="dashboard-card camera-card">
<div class="card-header">
<div class="card-icon">🗺️</div>
<h3 class="card-title">Map Viewer</h3>
</div>
</div>
</a>
<div class="section-header"><h2>🎮 Control</h2></div>
<a href="/robot_control" class="dashboard-card-link">
<div class="dashboard-card control-card">
<div class="card-header">
<div class="card-icon">🎮</div>
<h3 class="card-title">Robot Control</h3>
</div>
</div>
</a>
<a href="/slam" class="dashboard-card-link">
<div class="dashboard-card control-card">
<div class="card-header">
<div class="card-icon">🗺️</div>
<h3 class="card-title">SLAM</h3>
</div>
</div>
</a>
<div class="dashboard-card system-card" style="grid-column: span 2;">
<div class="card-header">
<div class="card-icon">⚙️</div>
<h3 class="card-title">System Control</h3>
</div>
<div class="card-body">
<div class="system-control-item">
<span class="control-label">🤖 Robot Base</span>
<label class="switch">
<input type="checkbox" id="robot_base_toggle" onchange="toggleSystem('robot_base', this.checked)">
<span class="slider"></span>
</label>
</div>
<div class="system-control-item">
<span class="control-label">📷 Astra Camera</span>
<label class="switch">
<input type="checkbox" id="astra_toggle" onchange="toggleSystem('astra', this.checked)">
<span class="slider"></span>
</label>
</div>
<div class="system-control-item">
<span class="control-label">👤 People Tracker</span>
<label class="switch">
<input type="checkbox" id="track_people_toggle" onchange="toggleSystem('track_people', this.checked)">
<span class="slider"></span>
</label>
</div>
<div class="system-status" id="system_status">Checking system status...</div>
</div>
</div>
</div>
<div class="footer">
<p>Robot Control System v1.0 | Powered by ROS2 & Web Video Server</p>
</div>
</div>
<script>
function createParticles() {
  const container = document.getElementById('particles');
  if (!container) return;
  for (let i = 0; i < 25; i++) {
    const particle = document.createElement('div');
    particle.className = 'particle';
    particle.style.left = Math.random() * 100 + '%';
    particle.style.top = Math.random() * 100 + '%';
    particle.style.animationDelay = Math.random() * 8 + 's';
    particle.style.animationDuration = (6 + Math.random() * 4) + 's';
    particle.style.width = (2 + Math.random() * 4) + 'px';
    particle.style.height = particle.style.width;
    container.appendChild(particle);
  }
}
function addRippleEffect() {
  const buttons = document.querySelectorAll('.btn');
  buttons.forEach(btn => {
    btn.addEventListener('click', function(e) {
      const ripple = document.createElement('span');
      ripple.className = 'ripple';
      const rect = btn.getBoundingClientRect();
      const size = Math.max(rect.width, rect.height);
      ripple.style.width = ripple.style.height = size + 'px';
      ripple.style.left = (e.clientX - rect.left - size/2) + 'px';
      ripple.style.top = (e.clientY - rect.top - size/2) + 'px';
      btn.appendChild(ripple);
      setTimeout(() => ripple.remove(), 600);
    });
  });
}
function updateVoltage() {
  fetch('/get_voltage')
    .then(response => response.json())
    .then(data => {
      const display = document.getElementById('voltage-display');
      if (display && data.voltage) {
        display.innerHTML = '<span>🔋 </span><span>' + data.voltage.toFixed(1) + 'V</span>';
      }
    })
    .catch(err => {});
}
document.addEventListener('DOMContentLoaded', function() {
  createParticles();
  addRippleEffect();
  updateVoltage();
  setInterval(updateVoltage, 5000);
  updateSystemStatus();
  setInterval(updateSystemStatus, 8000);
});
function toggleSystem(target, enable) {
  const toggle = document.getElementById(target + '_toggle');
  const statusDiv = document.getElementById('system_status');
  const action = enable ? 'start' : 'stop';
  if (!enable) {
    if (toggle) toggle.disabled = true;
    fetch('/system_control?action=' + action + '&target=' + target)
      .then(response => response.json())
      .then(data => {
        if (data.status === 'success') {
          statusDiv.textContent = target + ' stopped successfully';
          statusDiv.style.color = '#06d6a0';
          if (toggle) toggle.checked = false;
        } else {
          statusDiv.textContent = 'Error: ' + data.message;
          statusDiv.style.color = '#f44336';
          if (toggle) toggle.checked = true;
        }
        if (toggle) toggle.disabled = false;
        setTimeout(() => {
          statusDiv.textContent = 'System running normally';
          statusDiv.style.color = 'rgba(224, 224, 255, 0.7)';
        }, 3000);
      })
      .catch(err => {
        console.error('Error:', err);
        statusDiv.textContent = 'Connection error';
        statusDiv.style.color = '#f44336';
        if (toggle) toggle.checked = true;
        if (toggle) toggle.disabled = false;
      });
    return;
  }
  if (toggle) toggle.disabled = true;
  fetch('/system_control?action=' + action + '&target=' + target)
    .then(response => response.json())
    .then(data => {
      if (data.status === 'success') {
        statusDiv.textContent = target + ' started successfully';
        statusDiv.style.color = '#06d6a0';
        if (toggle) toggle.checked = true;
      } else {
        statusDiv.textContent = 'Error: ' + data.message;
        statusDiv.style.color = '#f44336';
        if (toggle) toggle.checked = false;
      }
      if (toggle) toggle.disabled = false;
      setTimeout(() => {
        statusDiv.textContent = 'System running normally';
        statusDiv.style.color = 'rgba(224, 224, 255, 0.7)';
      }, 3000);
    })
    .catch(err => {
      console.error('Error toggling system:', err);
      statusDiv.textContent = 'Connection error';
      statusDiv.style.color = '#f44336';
      if (toggle) toggle.checked = false;
      if (toggle) toggle.disabled = false;
    });
}
function updateSystemStatus() {
  fetch('/system_control?action=status&target=all_status')
    .then(response => response.json())
    .then(data => {
      if (data.status === 'success') {
        const robotBaseToggle = document.getElementById('robot_base_toggle');
        const astraToggle = document.getElementById('astra_toggle');
        const trackPeopleToggle = document.getElementById('track_people_toggle');
        if (robotBaseToggle) robotBaseToggle.checked = data.robot_base_running;
        if (astraToggle) astraToggle.checked = data.astra_running;
        if (trackPeopleToggle) trackPeopleToggle.checked = data.track_people_running;
      }
    })
    .catch(err => console.error('Error fetching system status:', err));
}
</script>
</body>
</html>)RAW";

static const char* kRobotControlHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Robot Control</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; position: relative; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.container { max-width: 800px; margin: 0 auto; background: rgba(26, 26, 46, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; padding: 20px; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.3), 0 0 15px rgba(58, 134, 255, 0.2); }
h1 { color: #e0e0ff; text-align: center; margin-bottom: 30px; font-size: 30px; font-weight: 800; text-shadow: 0 0 20px rgba(58, 134, 255, 0.5); background: linear-gradient(90deg, #3a86ff, #8338ec); -webkit-background-clip: text; -webkit-text-fill-color: transparent; }
h2 { color: #e0e0ff; margin-bottom: 15px; font-size: 22px; font-weight: 700; text-shadow: 0 0 10px rgba(58, 134, 255, 0.3); }
h3 { color: #e0e0ff; margin-bottom: 10px; font-size: 18px; font-weight: 600; }
.stream-section { margin-bottom: 30px; }
.stream-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; flex-wrap: wrap; gap: 10px; }
.stream-container { border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; overflow: hidden; position: relative; box-shadow: 0 0 15px rgba(58, 134, 255, 0.2); }
img { width: 100%; height: auto; display: block; }
.joystick-section { margin-top: 30px; }
#joystick { width: 300px; height: 300px; margin: 0 auto; background: rgba(224, 224, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 50%; position: relative; box-shadow: 0 0 20px rgba(58, 134, 255, 0.2); }
#joystick-knob { width: 60px; height: 60px; background: linear-gradient(135deg, #3a86ff, #8338ec); border: 2px solid rgba(224, 224, 255, 0.5); border-radius: 50%; position: absolute; top: 120px; left: 120px; cursor: grab; box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); transition: transform 0.1s ease; }
#joystick-knob:active { cursor: grabbing; transform: scale(1.1); box-shadow: 0 0 20px rgba(58, 134, 255, 0.7); }
.controls { margin-top: 20px; text-align: center; }
button { margin: 5px; padding: 12px 24px; font-size: 16px; font-weight: 600; border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; cursor: pointer; transition: all 0.3s ease; background: rgba(58, 134, 255, 0.1); color: #e0e0ff; position: relative; overflow: hidden; }
button::before { content: ''; position: absolute; top: 0; left: -100%; width: 100%; height: 100%; background: linear-gradient(90deg, transparent, rgba(58, 134, 255, 0.3), transparent); transition: left 0.5s; }
button:hover::before { left: 100%; }
button:hover { transform: scale(1.05); box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); border-color: rgba(58, 134, 255, 0.6); }
.btn-forward { background: rgba(76, 175, 80, 0.1); border-color: rgba(76, 175, 80, 0.3); }
.btn-forward:hover { box-shadow: 0 0 15px rgba(76, 175, 80, 0.5); border-color: rgba(76, 175, 80, 0.6); }
.btn-backward { background: rgba(244, 67, 54, 0.1); border-color: rgba(244, 67, 54, 0.3); }
.btn-backward:hover { box-shadow: 0 0 15px rgba(244, 67, 54, 0.5); border-color: rgba(244, 67, 54, 0.6); }
.btn-left { background: rgba(33, 150, 243, 0.1); border-color: rgba(33, 150, 243, 0.3); }
.btn-left:hover { box-shadow: 0 0 15px rgba(33, 150, 243, 0.5); border-color: rgba(33, 150, 243, 0.6); }
.btn-right { background: rgba(255, 152, 0, 0.1); border-color: rgba(255, 152, 0, 0.3); }
.btn-right:hover { box-shadow: 0 0 15px rgba(255, 152, 0, 0.5); border-color: rgba(255, 152, 0, 0.6); }
.btn-stop { background: rgba(158, 158, 158, 0.1); border-color: rgba(158, 158, 158, 0.3); }
.btn-stop:hover { box-shadow: 0 0 15px rgba(158, 158, 158, 0.5); border-color: rgba(158, 158, 158, 0.6); }
.btn-fullscreen { background: rgba(156, 39, 176, 0.1); border-color: rgba(156, 39, 176, 0.3); }
.btn-fullscreen:hover { box-shadow: 0 0 15px rgba(156, 39, 176, 0.5); border-color: rgba(156, 39, 176, 0.6); }
.size-control { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
.size-control label { font-weight: bold; color: #e0e0ff; }
.size-control input[type="range"] { width: 150px; accent-color: #3a86ff; }
.size-control span { min-width: 60px; color: #e0e0ff; }
.status { margin-top: 20px; padding: 15px; background: rgba(26, 26, 46, 0.6); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; }
.battery { margin-top: 15px; padding-top: 10px; border-top: 1px solid rgba(58, 134, 255, 0.3); }
.battery-bar { width: 100%; height: 20px; background: rgba(224, 224, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 10px; overflow: hidden; margin-top: 5px; }
.battery-level { height: 100%; background: linear-gradient(90deg, #4CAF50, #81C784); transition: width 0.3s ease; box-shadow: 0 0 10px rgba(76, 175, 80, 0.5); }
#status-message, #last-command, #voltage { color: #e0e0ff; margin-bottom: 10px; }
.fullscreen-mode { position: fixed; top: 0; left: 0; width: 100vw; height: 100vh; z-index: 9999; background: #0a0a12; padding: 0; margin: 0; }
.fullscreen-mode .stream-container { width: 100%; height: 100%; border: none; }
.fullscreen-mode img { width: 100%; height: 100%; object-fit: contain; }
.fullscreen-mode .stream-header { position: absolute; top: 10px; left: 10px; right: 10px; z-index: 10000; background: rgba(26, 26, 46, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); padding: 10px; border-radius: 5px; border: 1px solid rgba(58, 134, 255, 0.3); }
.fullscreen-mode h1, .fullscreen-mode .joystick-section, .fullscreen-mode .controls, .fullscreen-mode .status { display: none; }
.fullscreen-mode .size-control label, .fullscreen-mode .size-control span { color: #e0e0ff; }
</style>
</head>
<body>
<div class="particles" id="particles"></div>
<div class="glow-effect"></div>
<div class="container">
<h1>Robot Control Dashboard</h1>
<div class="stream-section">
<div class="stream-header">
<h2>Live Stream</h2>
<div class="size-control">
<label>Size:</label>
<input type="range" id="videoSize" min="30" max="100" value="100" oninput="updateVideoSize(this.value)">
<span id="sizeValue">100%</span>
<button class="btn-fullscreen" onclick="toggleFullscreen()">Fullscreen</button>
</div>
</div>
<div class="stream-container" id="streamContainer">
<img alt="Live Stream" id="videoStream" style="display:none"><script>document.getElementById('videoStream').src='/stream?topic=/camera/color/image_raw&type=mjpeg&_t='+Date.now();document.getElementById('videoStream').style.display='block';</script>
</div>
</div>
<div style="text-align: center; margin: 20px 0; position: relative; z-index: 100;">
<button onclick="window.location.href='/'" style="background: rgba(158, 158, 158, 0.3); border: 1px solid rgba(158, 158, 158, 0.5); padding: 12px 30px; font-size: 16px; font-weight: 600; border-radius: 8px; cursor: pointer; transition: all 0.3s ease; color: #e0e0ff; box-shadow: 0 0 10px rgba(0,0,0,0.3);">
← Back to Dashboard
</button>
</div>
<div class="joystick-section">
<h2>Joystick Control</h2>
<div id="joystick">
<div id="joystick-knob"></div>
</div>
</div>
<div class="controls">
<h2>Button Controls</h2>
<button class="btn-forward" onclick="sendCommand(0.2, 0)">Forward</button>
<button class="btn-backward" onclick="sendCommand(-0.2, 0)">Backward</button><br>
<button class="btn-left" onclick="sendCommand(0, 0.2)">Left</button>
<button class="btn-stop" onclick="sendCommand(0, 0)">Stop</button>
<button class="btn-right" onclick="sendCommand(0, -0.2)">Right</button>
</div>
<div class="status">
<h2>Status</h2>
<div id="status-message">Ready</div>
<div id="last-command">Last command: None</div>
<div class="battery">
<h3>Battery</h3>
<div id="voltage">Voltage: -- V</div>
<div id="battery-level" class="battery-bar"></div>
</div>
</div>
</div>
<script>
let joystickActive = false;
let joystickKnob = document.getElementById('joystick-knob');
let joystick = document.getElementById('joystick');
let statusMessage = document.getElementById('status-message');
let lastCommand = document.getElementById('last-command');
let isFullscreen = false;

function updateVideoSize(size) {
  const container = document.getElementById('streamContainer');
  const sizeValue = document.getElementById('sizeValue');
  container.style.width = size + '%';
  container.style.margin = '0 auto';
  sizeValue.textContent = size + '%';
}

function toggleFullscreen() {
  const container = document.getElementById('streamContainer');
  if (!isFullscreen) {
    document.body.classList.add('fullscreen-mode');
    isFullscreen = true;
  } else {
    document.body.classList.remove('fullscreen-mode');
    isFullscreen = false;
  }
}

document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && isFullscreen) {
    toggleFullscreen();
  }
});

function sendCommand(linear, angular_z) {
  navigator.sendBeacon('/control_joystick?linear=' + linear + '&angular_z=' + angular_z);
}

function getJoystickPosition(e) {
  let rect = joystick.getBoundingClientRect();
  let x = e.clientX - rect.left - 150;
  let y = e.clientY - rect.top - 150;
  let distance = Math.sqrt(x*x + y*y);
  let maxDistance = 120;
  if (distance > maxDistance) {
    let angle = Math.atan2(y, x);
    x = Math.cos(angle) * maxDistance;
    y = Math.sin(angle) * maxDistance;
  }
  return {x: x, y: y};
}

joystickKnob.addEventListener('mousedown', (e) => {
  joystickActive = true;
  document.addEventListener('mousemove', handleMouseMove);
  document.addEventListener('mouseup', handleMouseUp);
});

function handleMouseMove(e) {
  if (joystickActive) {
    let pos = getJoystickPosition(e);
    joystickKnob.style.left = (120 + pos.x) + 'px';
    joystickKnob.style.top = (120 + pos.y) + 'px';
    let linear = -pos.y / 120 * 0.3;
    let angular = -pos.x / 120 * 0.5;
    sendCommand(linear, angular);
  }
}

function handleMouseUp() {
  joystickActive = false;
  joystickKnob.style.left = '120px';
  joystickKnob.style.top = '120px';
  sendCommand(0, 0);
  document.removeEventListener('mousemove', handleMouseMove);
  document.removeEventListener('mouseup', handleMouseUp);
}

joystickKnob.addEventListener('touchstart', (e) => {
  e.preventDefault();
  joystickActive = true;
  document.addEventListener('touchmove', handleTouchMove);
  document.addEventListener('touchend', handleTouchEnd);
});

function handleTouchMove(e) {
  if (joystickActive) {
    e.preventDefault();
    let touch = e.touches[0];
    let pos = getJoystickPosition(touch);
    joystickKnob.style.left = (120 + pos.x) + 'px';
    joystickKnob.style.top = (120 + pos.y) + 'px';
    let linear = -pos.y / 120 * 0.3;
    let angular = -pos.x / 120 * 0.5;
    sendCommand(linear, angular);
  }
}

function handleTouchEnd() {
  joystickActive = false;
  joystickKnob.style.left = '120px';
  joystickKnob.style.top = '120px';
  sendCommand(0, 0);
  document.removeEventListener('touchmove', handleTouchMove);
  document.removeEventListener('touchend', handleTouchEnd);
}

function updateBatteryStatus() {
  fetch('/get_voltage')
    .then(response => response.json())
    .then(data => {
      const voltage = data.voltage;
      document.getElementById('voltage').textContent = 'Voltage: ' + voltage.toFixed(2) + ' V';
      const minVoltage = 10.0;
      const maxVoltage = 12.0;
      let percentage = Math.min(100, Math.max(0, ((voltage - minVoltage) / (maxVoltage - minVoltage)) * 100));
      const batteryBar = document.getElementById('battery-level');
      if (batteryBar) {
        batteryBar.style.width = percentage + '%';
        if (percentage > 70) {
          batteryBar.style.backgroundColor = '#4CAF50';
        } else if (percentage > 30) {
          batteryBar.style.backgroundColor = '#ff9800';
        } else {
          batteryBar.style.backgroundColor = '#f44336';
        }
      }
    })
    .catch(error => {
      console.error('Error fetching battery status:', error);
    });
}

function stopStream() {
  const img = document.getElementById('videoStream');
  if (img) { img.src = ''; }
}
// pagehide fires on mobile even when page goes into bfcache (iOS Safari)
window.addEventListener('pagehide', stopStream);
// visibilitychange: pause stream when tab hidden, resume when visible
document.addEventListener('visibilitychange', function() {
  if (document.hidden) {
    stopStream();
  } else {
    const img = document.getElementById('videoStream');
    if (img) {
      img.src = '/stream?topic=/camera/color/image_raw&type=mjpeg&_t=' + Date.now();
      img.style.display = 'block';
    }
  }
});

setInterval(updateBatteryStatus, 10000);
updateBatteryStatus();
</script>
</body>
</html>)RAW";

static const char* kStreamViewerHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>{{title}}</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; position: relative; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.container { max-width: 1200px; margin: 0 auto; background: rgba(26, 26, 46, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; padding: 20px; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.3), 0 0 15px rgba(58, 134, 255, 0.2); }
h1 { color: #e0e0ff; text-align: center; margin-bottom: 30px; font-size: 30px; font-weight: 800; text-shadow: 0 0 20px rgba(58, 134, 255, 0.5); background: linear-gradient(90deg, #3a86ff, #8338ec); -webkit-background-clip: text; -webkit-text-fill-color: transparent; }
.stream-container { border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; overflow: hidden; box-shadow: 0 0 15px rgba(58, 134, 255, 0.2); }
img { width: 100%; height: auto; display: block; }
.back-link { display: inline-block; margin-top: 20px; padding: 10px 20px; border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; color: #e0e0ff; text-decoration: none; transition: all 0.3s ease; background: rgba(58, 134, 255, 0.1); }
.back-link:hover { transform: scale(1.05); box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); border-color: rgba(58, 134, 255, 0.6); }
</style>
</head>
<body>
<div class="container">
<h1>{{title}}</h1>
<div class="stream-container">
{{viewer}}
</div>
<a href="/" class="back-link">Back to Dashboard</a>
</div>
<script>
(function() {
  // Cache-bust to prevent mobile browsers from reusing stale connections
  var el = document.querySelector('.stream-container img, .stream-container video');
  if (el && el.src) {
    el.src = el.src + (el.src.indexOf('?') >= 0 ? '&' : '?') + '_t=' + Date.now();
  }
  // pagehide: reliably fires on mobile when navigating away (iOS Safari bfcache)
  window.addEventListener('pagehide', function() {
    if (el) el.src = '';
  });
  // When page becomes visible again, restart the stream with fresh URL
  document.addEventListener('visibilitychange', function() {
    if (!document.hidden && el) {
      var src = el.src.replace(/&?_t=\d+/, '');
      el.src = src + (src.indexOf('?') >= 0 ? '&' : '?') + '_t=' + Date.now();
    }
  });
})();
</script>
</body>
</html>)RAW";

static const char* kFallImagesHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Fall Detection Images</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; position: relative; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.container { max-width: 1200px; margin: 0 auto; }
h1 { text-align: center; margin-bottom: 40px; font-size: 36px; font-weight: 800; text-shadow: 0 0 20px rgba(244, 67, 54, 0.5); background: linear-gradient(90deg, #f44336, #ff9800); -webkit-background-clip: text; -webkit-text-fill-color: transparent; }
.back-button { display: inline-block; padding: 10px 20px; margin-bottom: 30px; background: rgba(58, 134, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; color: #e0e0ff; text-decoration: none; transition: all 0.3s ease; }
.back-button:hover { background: rgba(58, 134, 255, 0.2); box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); }
.image-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 20px; }
.image-card { background: rgba(26, 26, 46, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(244, 67, 54, 0.3); border-radius: 12px; overflow: hidden; transition: all 0.3s ease; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.3), 0 0 15px rgba(244, 67, 54, 0.2); }
.image-card:hover { transform: translateY(-5px); box-shadow: 0 8px 30px rgba(0, 0, 0, 0.4), 0 0 25px rgba(244, 67, 54, 0.4); border-color: rgba(244, 67, 54, 0.6); }
.image-container { padding: 15px; text-align: center; }
.image-container img { max-width: 100%; max-height: 200px; object-fit: cover; border-radius: 8px; }
.image-info { padding: 15px; border-top: 1px solid rgba(244, 67, 54, 0.3); }
.image-info h3 { margin-bottom: 10px; color: #f44336; }
.image-info p { color: rgba(224, 224, 255, 0.7); font-size: 14px; }
.no-images { text-align: center; padding: 60px 20px; background: rgba(26, 26, 46, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; }
.delete-button { display: inline-block; padding: 10px 20px; margin-bottom: 30px; margin-left: 15px; background: rgba(244, 67, 54, 0.1); border: 1px solid rgba(244, 67, 54, 0.5); border-radius: 8px; color: #f44336; text-decoration: none; transition: all 0.3s ease; cursor: pointer; }
.delete-button:hover { background: rgba(244, 67, 54, 0.2); box-shadow: 0 0 15px rgba(244, 67, 54, 0.5); }
.button-group { margin-bottom: 30px; }
</style>
<script>
function deleteAllImages() {
  if (confirm('Are you sure you want to delete all fall detection images? This action cannot be undone.')) {
    var xhr = new XMLHttpRequest();
    xhr.open('POST', '/delete_all_fall_images', true);
    xhr.onreadystatechange = function() {
      if (xhr.readyState === 4 && xhr.status === 200) {
        var response = JSON.parse(xhr.responseText);
        if (response.status === 'success') {
          alert('All images deleted successfully!');
          window.location.reload();
        } else {
          alert('Failed to delete images: ' + response.message);
        }
      }
    };
    xhr.send();
  }
}
</script>
</head>
<body>
<div class="container">
<div class="button-group">
<a href="/" class="back-button">← Back to Dashboard</a>
<button class="delete-button" onclick="deleteAllImages()">🗑️ Delete All Images</button>
</div>
<h1>Fall Detection Images</h1>
<div class="image-grid">
{{image_cards}}
</div>
</div>
</body>
</html>)RAW";

static const char* kMapViewerHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Map Viewer</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', 'PingFang SC', 'Microsoft YaHei', Arial, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; position: relative; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.container { max-width: 1200px; margin: 0 auto; }
h1 { text-align: center; margin-bottom: 30px; font-size: 32px; font-weight: 800; text-shadow: 0 0 20px rgba(58, 134, 255, 0.5); background: linear-gradient(90deg, #3a86ff, #8338ec); -webkit-background-clip: text; -webkit-text-fill-color: transparent; }
.back-button { display: inline-block; padding: 12px 24px; margin-bottom: 30px; background: rgba(58, 134, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; color: #e0e0ff; text-decoration: none; transition: all 0.3s ease; font-size: 16px; font-weight: 600; }
.back-button:hover { background: rgba(58, 134, 255, 0.2); box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); border-color: rgba(58, 134, 255, 0.6); }
.image-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(400px, 1fr)); gap: 20px; }
.image-card { background: rgba(22, 33, 62, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; overflow: hidden; transition: all 0.3s ease; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.3), 0 0 15px rgba(58, 134, 255, 0.2); }
.image-card:hover { transform: translateY(-5px); box-shadow: 0 8px 30px rgba(0, 0, 0, 0.4), 0 0 25px rgba(58, 134, 255, 0.4); border-color: rgba(58, 134, 255, 0.6); }
.image-container { padding: 20px; text-align: center; }
.image-container img { max-width: 100%; max-height: 400px; object-fit: contain; border-radius: 8px; background: #000; }
.image-info { padding: 20px; border-top: 1px solid rgba(58, 134, 255, 0.3); }
.image-info h3 { margin-bottom: 10px; color: #3a86ff; font-size: 18px; }
.image-info p { color: rgba(224, 224, 255, 0.7); font-size: 14px; margin-bottom: 8px; }
.no-images { text-align: center; padding: 80px 20px; background: rgba(22, 33, 62, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; }
.no-images h3 { font-size: 24px; color: #e0e0ff; margin-bottom: 15px; }
.no-images p { color: rgba(224, 224, 255, 0.6); font-size: 16px; }
.modal { display: none; position: fixed; z-index: 1000; left: 0; top: 0; width: 100%; height: 100%; overflow: auto; background-color: rgba(0,0,0,0.9); backdrop-filter: blur(5px); }
.modal-content { margin: 5% auto; display: block; max-width: 90%; max-height: 85vh; border-radius: 8px; box-shadow: 0 0 30px rgba(58, 134, 255, 0.5); }
.modal-content:hover { cursor: zoom-out; }
.close-modal { position: absolute; top: 20px; right: 35px; color: #f1f1f1; font-size: 40px; font-weight: bold; transition: 0.3s; cursor: pointer; }
.close-modal:hover, .close-modal:focus { color: #bbb; text-decoration: none; cursor: pointer; }
.modal-caption { margin: auto; display: block; width: 80%; max-width: 700px; text-align: center; color: #ccc; padding: 10px 0; height: 50px; font-size: 18px; }
</style>
</head>
<body>
<div class="container">
<a href="/" class="back-button">← Back to Dashboard</a>
<h1>🗺️ Map Viewer</h1>
<div class="image-grid">
{{map_cards}}
</div>
</div>

<div id="mapModal" class="modal">
<span class="close-modal" onclick="closeModal()">&times;</span>
<img class="modal-content" id="modalImage">
<div class="modal-caption" id="modalCaption"></div>
</div>

<script>
function openModal(img, caption) {
  document.getElementById('mapModal').style.display = 'block';
  document.getElementById('modalImage').src = img;
  document.getElementById('modalCaption').innerHTML = caption;
}

function closeModal() {
  document.getElementById('mapModal').style.display = 'none';
}

document.getElementById('mapModal').addEventListener('click', function(e) {
  if (e.target === this) {
    closeModal();
  }
});
</script>
</body>
</html>)RAW";

static const char* kSlamHtml = R"RAW(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SLAM Mapping</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body { font-family: 'Segoe UI', 'PingFang SC', 'Microsoft YaHei', Arial, sans-serif; margin: 0; padding: 20px; min-height: 100vh; background: linear-gradient(135deg, #0a0a12 0%, #1a1a2e 50%, #16213e 100%); color: #e0e0ff; position: relative; overflow-x: hidden; }
body::before { content: ''; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: url('data:image/svg+xml,%3Csvg width=60 height=60 viewBox=0 0 60 60 xmlns=http://www.w3.org/2000/svg%3E%3Cg fill=none fill-rule=evenodd%3E%3Cg fill=%233a86ff fill-opacity=0.05%3E%3Cpath d=M36 34v-4h-2v4h-4v2h4v4h2v-4h4v-2h-4zm0-30V0h-2v4h-4v2h4v4h2V6h4V4h-4zM6 34v-4H4v4H0v2h4v4h2v-4h4v-2H6zM6 4V0H4v4H0v2h4v4h2V6h4V4H6z/%3E%3C/g%3E%3C/g%3E%3C/svg%3E'); z-index: -1; }
.particles { position: fixed; top: 0; left: 0; width: 100%; height: 100%; pointer-events: none; z-index: 0; overflow: hidden; }
.particle { position: absolute; background: rgba(58, 134, 255, 0.6); border-radius: 50%; animation: float 8s infinite ease-in-out; }
@keyframes float { 0%, 100% { transform: translateY(0) scale(1); opacity: 0.6; } 50% { transform: translateY(-100px) scale(1.5); opacity: 0.3; } }
.glow-effect { position: fixed; top: 50%; left: 50%; transform: translate(-50%, -50%); width: 800px; height: 800px; background: radial-gradient(circle, rgba(58, 134, 255, 0.1) 0%, transparent 70%); pointer-events: none; z-index: 0; }
.container { max-width: 900px; margin: 0 auto; position: relative; z-index: 1; }
h1 { font-size: 32px; font-weight: 800; text-align: center; margin-bottom: 30px; background: linear-gradient(90deg, #3a86ff, #8338ec, #3a86ff); -webkit-background-clip: text; -webkit-text-fill-color: transparent; background-size: 200% auto; animation: shine 3s linear infinite; text-shadow: 0 0 30px rgba(58, 134, 255, 0.3); }
@keyframes shine { to { background-position: 200% center; } }
.slam-cards { display: grid; grid-template-columns: repeat(3, 1fr); gap: 20px; margin-bottom: 30px; }
.slam-card { background: rgba(22, 33, 62, 0.8); backdrop-filter: blur(10px); -webkit-backdrop-filter: blur(10px); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 12px; padding: 30px; text-align: center; transition: all 0.3s ease; cursor: pointer; }
.slam-card:hover { transform: translateY(-5px); box-shadow: 0 12px 35px rgba(58, 134, 255, 0.3); border-color: rgba(58, 134, 255, 0.6); }
.slam-card.start-mapping { border-color: rgba(6, 214, 160, 0.3); }
.slam-card.start-mapping:hover { box-shadow: 0 12px 35px rgba(6, 214, 160, 0.3); border-color: rgba(6, 214, 160, 0.6); }
.slam-card.save-map { border-color: rgba(255, 152, 0, 0.3); }
.slam-card.save-map:hover { box-shadow: 0 12px 35px rgba(255, 152, 0, 0.3); border-color: rgba(255, 152, 0, 0.6); }
.slam-card.stop-mapping { border-color: rgba(244, 67, 54, 0.3); }
.slam-card.stop-mapping:hover { box-shadow: 0 12px 35px rgba(244, 67, 54, 0.3); border-color: rgba(244, 67, 54, 0.6); }
.slam-card-icon { font-size: 48px; margin-bottom: 15px; }
.slam-card-title { font-size: 22px; font-weight: 700; margin-bottom: 10px; color: #e0e0ff; }
.slam-card-desc { font-size: 14px; color: #aaa; }
.status-message { text-align: center; padding: 15px; margin-bottom: 30px; background: rgba(26, 26, 46, 0.8); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; font-size: 14px; color: #e0e0ff; min-height: 50px; }
.status-message.success { color: #06d6a0; border-color: rgba(6, 214, 160, 0.5); }
.status-message.error { color: #f44336; border-color: rgba(244, 67, 54, 0.5); }
.stream-section { margin-bottom: 30px; }
.stream-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; flex-wrap: wrap; gap: 10px; }
.stream-header h2 { font-size: 22px; font-weight: 700; color: #e0e0ff; text-shadow: 0 0 10px rgba(58, 134, 255, 0.3); }
.stream-container { border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; overflow: hidden; position: relative; box-shadow: 0 0 15px rgba(58, 134, 255, 0.2); }
img { width: 100%; height: auto; display: block; }
.size-control { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
.size-control label { font-weight: bold; color: #e0e0ff; }
.size-control input[type="range"] { width: 150px; accent-color: #3a86ff; }
.size-control span { min-width: 60px; color: #e0e0ff; }
.joystick-section { margin-top: 30px; }
.joystick-section h2 { font-size: 22px; font-weight: 700; color: #e0e0ff; text-shadow: 0 0 10px rgba(58, 134, 255, 0.3); margin-bottom: 20px; text-align: center; }
#joystick { width: 300px; height: 300px; margin: 0 auto; background: rgba(224, 224, 255, 0.1); border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 50%; position: relative; box-shadow: 0 0 20px rgba(58, 134, 255, 0.2); }
#joystick-knob { width: 60px; height: 60px; background: linear-gradient(135deg, #3a86ff, #8338ec); border: 2px solid rgba(224, 224, 255, 0.5); border-radius: 50%; position: absolute; top: 120px; left: 120px; cursor: grab; box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); transition: transform 0.1s ease; }
#joystick-knob:active { cursor: grabbing; transform: scale(1.1); box-shadow: 0 0 20px rgba(58, 134, 255, 0.7); }
.controls { margin-top: 20px; text-align: center; }
button { margin: 5px; padding: 12px 24px; font-size: 16px; font-weight: 600; border: 1px solid rgba(58, 134, 255, 0.3); border-radius: 8px; cursor: pointer; transition: all 0.3s ease; background: rgba(58, 134, 255, 0.1); color: #e0e0ff; position: relative; overflow: hidden; }
button::before { content: ''; position: absolute; top: 0; left: -100%; width: 100%; height: 100%; background: linear-gradient(90deg, transparent, rgba(58, 134, 255, 0.3), transparent); transition: left 0.5s; }
button:hover::before { left: 100%; }
button:hover { transform: scale(1.05); box-shadow: 0 0 15px rgba(58, 134, 255, 0.5); border-color: rgba(58, 134, 255, 0.6); }
.btn-forward { background: rgba(76, 175, 80, 0.1); border-color: rgba(76, 175, 80, 0.3); }
.btn-forward:hover { box-shadow: 0 0 15px rgba(76, 175, 80, 0.5); border-color: rgba(76, 175, 80, 0.6); }
.btn-backward { background: rgba(244, 67, 54, 0.1); border-color: rgba(244, 67, 54, 0.3); }
.btn-backward:hover { box-shadow: 0 0 15px rgba(244, 67, 54, 0.5); border-color: rgba(244, 67, 54, 0.6); }
.btn-left { background: rgba(33, 150, 243, 0.1); border-color: rgba(33, 150, 243, 0.3); }
.btn-left:hover { box-shadow: 0 0 15px rgba(33, 150, 243, 0.5); border-color: rgba(33, 150, 243, 0.6); }
.btn-right { background: rgba(255, 152, 0, 0.1); border-color: rgba(255, 152, 0, 0.3); }
.btn-right:hover { box-shadow: 0 0 15px rgba(255, 152, 0, 0.5); border-color: rgba(255, 152, 0, 0.6); }
.btn-stop { background: rgba(158, 158, 158, 0.1); border-color: rgba(158, 158, 158, 0.3); }
.btn-stop:hover { box-shadow: 0 0 15px rgba(158, 158, 158, 0.5); border-color: rgba(158, 158, 158, 0.6); }
.back-btn { display: block; text-align: center; margin-bottom: 30px; padding: 12px 30px; background: rgba(158, 158, 158, 0.1); border: 1px solid rgba(158, 158, 158, 0.3); border-radius: 8px; color: #e0e0ff; text-decoration: none; font-size: 16px; font-weight: 600; transition: all 0.3s ease; }
.back-btn:hover { background: rgba(158, 158, 158, 0.2); box-shadow: 0 0 15px rgba(158, 158, 158, 0.3); border-color: rgba(158, 158, 158, 0.5); }
@media (max-width: 768px) { .slam-cards { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<div class="particles" id="particles"></div>
<div class="glow-effect"></div>
<div class="container">
<h1>🗺️ SLAM Mapping</h1>
<a href="/" class="back-btn">← Back to Dashboard</a>

<div class="slam-cards">
<div class="slam-card start-mapping" onclick="startMapping()">
<div class="slam-card-icon">🚀</div>
<div class="slam-card-title">Start Mapping</div>
<div class="slam-card-desc">Start SLAM mapping process</div>
</div>
<div class="slam-card save-map" onclick="saveMap()">
<div class="slam-card-icon">💾</div>
<div class="slam-card-title">Save Map</div>
<div class="slam-card-desc">Save current map to file</div>
</div>
<div class="slam-card stop-mapping" onclick="stopMapping()">
<div class="slam-card-icon">🛑</div>
<div class="slam-card-title">Stop Mapping</div>
<div class="slam-card-desc">Stop SLAM mapping process</div>
</div>
</div>

<div class="status-message" id="status-message">Ready to start mapping</div>

<div class="stream-section">
<div class="stream-header">
<h2>🎥 Live View</h2>
<div class="size-control">
<label>Size:</label>
<input type="range" id="videoSize" min="30" max="100" value="100" oninput="updateVideoSize(this.value)">
<span id="sizeValue">100%</span>
</div>
</div>
<div class="stream-container" id="streamContainer">
<img alt="Live Stream" id="videoStream" style="display:none"><script>document.getElementById('videoStream').src='/stream?topic=/camera/color/image_raw&type=mjpeg&_t='+Date.now();document.getElementById('videoStream').style.display='block';</script>
</div>
</div>

<div class="joystick-section">
<h2>🎮 Joystick Control</h2>
<div id="joystick">
<div id="joystick-knob"></div>
</div>
</div>

<div class="controls">
<h2>⚡ Button Controls</h2>
<button class="btn-forward" onclick="sendCommand(0.2, 0)">Forward</button>
<button class="btn-backward" onclick="sendCommand(-0.2, 0)">Backward</button><br>
<button class="btn-left" onclick="sendCommand(0, 0.2)">Left</button>
<button class="btn-stop" onclick="sendCommand(0, 0)">Stop</button>
<button class="btn-right" onclick="sendCommand(0, -0.2)">Right</button>
</div>
</div>

<script>
function createParticles() {
  const container = document.getElementById('particles');
  if (!container) return;
  for (let i = 0; i < 25; i++) {
    const particle = document.createElement('div');
    particle.className = 'particle';
    particle.style.left = Math.random() * 100 + '%';
    particle.style.top = Math.random() * 100 + '%';
    particle.style.animationDelay = Math.random() * 8 + 's';
    particle.style.animationDuration = (6 + Math.random() * 4) + 's';
    particle.style.width = (2 + Math.random() * 4) + 'px';
    particle.style.height = particle.style.width;
    container.appendChild(particle);
  }
}

function updateVideoSize(size) {
  const container = document.getElementById('streamContainer');
  const sizeValue = document.getElementById('sizeValue');
  container.style.width = size + '%';
  container.style.margin = '0 auto';
  sizeValue.textContent = size + '%';
}

function startMapping() {
  const statusDiv = document.getElementById('status-message');
  statusDiv.textContent = 'Starting SLAM mapping...';
  statusDiv.className = 'status-message';
  
  fetch('/slam_action?action=start')
    .then(response => response.json())
    .then(data => {
      if (data.status === 'success') {
        statusDiv.textContent = 'SLAM mapping started successfully!';
        statusDiv.className = 'status-message success';
      } else {
        statusDiv.textContent = 'Error: ' + data.message;
        statusDiv.className = 'status-message error';
      }
      setTimeout(() => {
        statusDiv.textContent = 'Ready to start mapping';
        statusDiv.className = 'status-message';
      }, 5000);
    })
    .catch(err => {
      statusDiv.textContent = 'Connection error: ' + err.message;
      statusDiv.className = 'status-message error';
    });
}

function saveMap() {
  const statusDiv = document.getElementById('status-message');
  statusDiv.textContent = 'Saving map...';
  statusDiv.className = 'status-message';
  
  fetch('/slam_action?action=save')
    .then(response => response.json())
    .then(data => {
      if (data.status === 'success') {
        statusDiv.textContent = 'Map saved successfully! View in Map Viewer';
        statusDiv.className = 'status-message success';
      } else {
        statusDiv.textContent = 'Error: ' + data.message;
        statusDiv.className = 'status-message error';
      }
      setTimeout(() => {
        statusDiv.textContent = 'Ready to start mapping';
        statusDiv.className = 'status-message';
      }, 5000);
    })
    .catch(err => {
      statusDiv.textContent = 'Connection error: ' + err.message;
      statusDiv.className = 'status-message error';
    });
}

function stopMapping() {
  const statusDiv = document.getElementById('status-message');
  statusDiv.textContent = 'Stopping SLAM mapping...';
  statusDiv.className = 'status-message';
  
  fetch('/slam_action?action=stop')
    .then(response => response.json())
    .then(data => {
      if (data.status === 'success') {
        statusDiv.textContent = 'SLAM mapping stopped successfully!';
        statusDiv.className = 'status-message success';
      } else {
        statusDiv.textContent = 'Error: ' + data.message;
        statusDiv.className = 'status-message error';
      }
      setTimeout(() => {
        statusDiv.textContent = 'Ready to start mapping';
        statusDiv.className = 'status-message';
      }, 5000);
    })
    .catch(err => {
      statusDiv.textContent = 'Connection error: ' + err.message;
      statusDiv.className = 'status-message error';
    });
}

let joystickActive = false;
let joystickKnob = document.getElementById('joystick-knob');
let joystick = document.getElementById('joystick');

function sendCommand(linear, angular_z) {
  navigator.sendBeacon('/control_joystick?linear=' + linear + '&angular_z=' + angular_z);
}

function getJoystickPosition(e) {
  let rect = joystick.getBoundingClientRect();
  let x = e.clientX - rect.left - 150;
  let y = e.clientY - rect.top - 150;
  let distance = Math.sqrt(x*x + y*y);
  let maxDistance = 120;
  if (distance > maxDistance) {
    let angle = Math.atan2(y, x);
    x = Math.cos(angle) * maxDistance;
    y = Math.sin(angle) * maxDistance;
  }
  return {x: x, y: y};
}

joystickKnob.addEventListener('mousedown', (e) => {
  joystickActive = true;
  document.addEventListener('mousemove', handleMouseMove);
  document.addEventListener('mouseup', handleMouseUp);
});

function handleMouseMove(e) {
  if (joystickActive) {
    let pos = getJoystickPosition(e);
    joystickKnob.style.left = (120 + pos.x) + 'px';
    joystickKnob.style.top = (120 + pos.y) + 'px';
    let linear = -pos.y / 120 * 0.3;
    let angular = -pos.x / 120 * 0.5;
    sendCommand(linear, angular);
  }
}

function handleMouseUp() {
  joystickActive = false;
  joystickKnob.style.left = '120px';
  joystickKnob.style.top = '120px';
  sendCommand(0, 0);
  document.removeEventListener('mousemove', handleMouseMove);
  document.removeEventListener('mouseup', handleMouseUp);
}

joystickKnob.addEventListener('touchstart', (e) => {
  e.preventDefault();
  joystickActive = true;
  document.addEventListener('touchmove', handleTouchMove);
  document.addEventListener('touchend', handleTouchEnd);
});

function handleTouchMove(e) {
  if (joystickActive) {
    e.preventDefault();
    let touch = e.touches[0];
    let pos = getJoystickPosition(touch);
    joystickKnob.style.left = (120 + pos.x) + 'px';
    joystickKnob.style.top = (120 + pos.y) + 'px';
    let linear = -pos.y / 120 * 0.3;
    let angular = -pos.x / 120 * 0.5;
    sendCommand(linear, angular);
  }
}

function handleTouchEnd() {
  joystickActive = false;
  joystickKnob.style.left = '120px';
  joystickKnob.style.top = '120px';
  sendCommand(0, 0);
  document.removeEventListener('touchmove', handleTouchMove);
  document.removeEventListener('touchend', handleTouchEnd);
}

function stopStream() {
  const img = document.getElementById('videoStream');
  if (img) { img.src = ''; }
}

window.addEventListener('pagehide', stopStream);
document.addEventListener('visibilitychange', function() {
  if (document.hidden) {
    stopStream();
  } else {
    const img = document.getElementById('videoStream');
    if (img) {
      img.src = '/stream?topic=/camera/color/image_raw&type=mjpeg&_t=' + Date.now();
      img.style.display = 'block';
    }
  }
});

document.addEventListener('DOMContentLoaded', createParticles);
</script>
</body>
</html>)RAW";

// ── TemplateCache implementation ──────────────────────────────────────

void TemplateCache::load(const std::string& dir) {
  // 1. Always seed with built-in templates
  templates_["dashboard"]      = kDashboardHtml;
  templates_["robot_control"]  = kRobotControlHtml;
  templates_["stream_viewer"]  = kStreamViewerHtml;
  templates_["fall_images"]    = kFallImagesHtml;
  templates_["slam"]           = kSlamHtml;
  templates_["map_viewer"]     = kMapViewerHtml;

  std::cout << "[TemplateCache] Seeded " << templates_.size() << " built-in templates"
            << " (dashboard=" << strlen(kDashboardHtml) << "B"
            << ", robot_control=" << strlen(kRobotControlHtml) << "B"
            << ", stream_viewer=" << strlen(kStreamViewerHtml) << "B"
            << ", fall_images=" << strlen(kFallImagesHtml) << "B"
            << ", slam=" << strlen(kSlamHtml) << "B"
            << ", map_viewer=" << strlen(kMapViewerHtml) << "B"
            << ")" << std::endl;

  // 2. Try to override from disk (for easy editing without recompiling)
  if (!std::filesystem::exists(dir) || !std::filesystem::is_directory(dir)) {
    std::cout << "[TemplateCache] www dir not found (" << dir << "), using built-ins only." << std::endl;
    return;
  }

  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    if (!entry.is_regular_file()) continue;
    std::string filename = entry.path().filename().string();
    if (filename.size() < 6 || filename.substr(filename.size() - 5) != ".html")
      continue;

    std::ifstream file(entry.path());
    if (!file) continue;

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string name = filename.substr(0, filename.size() - 5);
    templates_[name] = buffer.str();
    std::cout << "[TemplateCache] Override from file: " << name << " ("
              << templates_[name].size() << " bytes)" << std::endl;
  }
}

std::string TemplateCache::render(
    const std::string& name,
    const std::unordered_map<std::string, std::string>& vars) const {
  auto it = templates_.find(name);
  if (it == templates_.end()) return "";

  std::string result = it->second;
  for (const auto& [key, value] : vars) {
    std::string placeholder = "{{" + key + "}}";
    size_t pos = 0;
    while ((pos = result.find(placeholder, pos)) != std::string::npos) {
      result.replace(pos, placeholder.length(), value);
      pos += value.length();
    }
  }
  return result;
}

}  // namespace web_video_server
