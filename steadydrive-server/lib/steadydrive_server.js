"use strict";
/*
 * Respond to commands over a websocket to access the steadydrive program
 * (same pattern as the Assignment 3 beatbox_server.js).
 *
 * Browser → socket.io event → UDP text command to steadydrive on
 * 127.0.0.1:12345 → its reply (JSON) → socket.io "<event>-reply".
 *
 *   'status'        → "status"        → 'status-reply'  (polled by the page, 10x/s)
 *   'target' (rpm)  → "target <rpm>"  → 'target-reply'
 *   'start'         → "start"         → 'start-reply'
 *   'stop'          → "stop"          → 'stop-reply'
 *
 * No reply within 1 s → 'steadydrive-error'.
 */

var socketio = require('socket.io');
var io;
var dgram    = require('dgram');

exports.listen = function(server) {
	io = socketio.listen(server);
	io.set('log level 1');

	io.sockets.on('connection', function(socket) {
		handleCommand(socket);
	});
};

function handleCommand(socket) {
	console.log("Setting up socket handlers.");

	socket.on('status', function() {
		relayToLocalPort(socket, "status", "status-reply", true);
	});
	socket.on('target', function(rpm) {
		var value = Number(rpm);
		if (!isFinite(value)) {
			socket.emit('target-reply', JSON.stringify({ok: false, cmd: "target", err: "rpm must be a number"}));
			return;
		}
		console.log("Got target command: " + value);
		relayToLocalPort(socket, "target " + value, "target-reply");
	});
	socket.on('start', function() {
		console.log("Got start command");
		relayToLocalPort(socket, "start", "start-reply");
	});
	socket.on('stop', function() {
		console.log("Got stop command");
		relayToLocalPort(socket, "stop", "stop-reply");
	});
};

function relayToLocalPort(socket, data, replyCommandName, quiet) {
	if (!quiet) {
		console.log('relaying to local port command: ' + data);
	}

	// Info for connecting to the local process via UDP
	var PORT = 12345;	// Port of local application
	var HOST = '127.0.0.1';
	var buffer = Buffer.from(data);

	var client = dgram.createSocket('udp4');
	var closed = false;
	function closeClient() {
		if (!closed) {
			closed = true;
			client.close();
		}
	}

	// Send an error if we have not got a reply in a second
	var errorTimer = setTimeout(function() {
		if (!quiet) {
			console.log("ERROR: No reply from local application.");
		}
		socket.emit("steadydrive-error", "SERVER ERROR: No response from steadydrive. Is it running?");
		closeClient();
	}, 1000);

	client.send(buffer, 0, buffer.length, PORT, HOST, function(err) {
		if (err) {
			console.log("UDP send error: " + err.message);
		}
	});

	// Handle an incoming message over the UDP from the local application.
	client.on('message', function(message) {
		clearTimeout(errorTimer);
		socket.emit(replyCommandName, message.toString('utf8'));
		closeClient();
	});

	client.on('error', function(err) {
		console.log("UDP client error: ", err.message);
		clearTimeout(errorTimer);
		closeClient();
	});
}
