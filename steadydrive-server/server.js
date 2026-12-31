"use strict";

// Server for HTTP and loading other server modules (same layout as the
// Assignment 3 beatbox-server).
// Install modules (on the target, in this folder):
//   $ npm install
//
// Launch server with (steadydrive must be running for live data):
//   $ node server.js
// Then browse to http://192.168.7.2:8088

var PORT_NUMBER = 8088;

var http = require('http');
var fs   = require('fs');
var path = require('path');
var mime = require('mime');

var PUBLIC_DIR = path.join(__dirname, 'public');


/*
 * Create the static web server
 */
var server = http.createServer(function(request, response) {
	var urlPath = decodeURIComponent(request.url.split('?')[0]);
	if (urlPath == '/') {
		urlPath = '/index.html';
	}

	// Only serve files inside public/ (no "../" escapes).
	var absPath = path.join(PUBLIC_DIR, path.normalize(urlPath));
	if (absPath.indexOf(PUBLIC_DIR + path.sep) !== 0) {
		send404(response);
		return;
	}
	serveStatic(response, absPath);
});

server.listen(PORT_NUMBER, function() {
	console.log("Server listening on port " + PORT_NUMBER +
		"  (from the PC: http://192.168.7.2:" + PORT_NUMBER + ")");
});

function serveStatic(response, absPath) {
	fs.stat(absPath, function(err, stats) {
		if (err || !stats.isFile()) {
			send404(response);
			return;
		}
		fs.readFile(absPath, function(err, data) {
			if (err) {
				send404(response);
			} else {
				sendFile(response, absPath, data);
			}
		});
	});
}

function send404(response) {
	response.writeHead(404, {'Content-Type': 'text/plain'});
	response.write('Error 404: resource not found.');
	response.end();
}

function sendFile(response, filePath, fileContents) {
	response.writeHead(
			200,
			{"content-type": mime.lookup(path.basename(filePath))}
		);
	response.end(fileContents);
}


/*
 * Create the steadydrive server to listen for the websocket
 */
var procServer = require('./lib/steadydrive_server');
procServer.listen(server);
