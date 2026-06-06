// Auto-generated. Do not edit!

// (in-package robot_bringup.srv)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;

//-----------------------------------------------------------


//-----------------------------------------------------------

class C_poseRequest {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.first_x = null;
      this.first_y = null;
      this.first_theta = null;
      this.pose_x = null;
      this.pose_y = null;
      this.theta = null;
    }
    else {
      if (initObj.hasOwnProperty('first_x')) {
        this.first_x = initObj.first_x
      }
      else {
        this.first_x = 0.0;
      }
      if (initObj.hasOwnProperty('first_y')) {
        this.first_y = initObj.first_y
      }
      else {
        this.first_y = 0.0;
      }
      if (initObj.hasOwnProperty('first_theta')) {
        this.first_theta = initObj.first_theta
      }
      else {
        this.first_theta = 0.0;
      }
      if (initObj.hasOwnProperty('pose_x')) {
        this.pose_x = initObj.pose_x
      }
      else {
        this.pose_x = 0.0;
      }
      if (initObj.hasOwnProperty('pose_y')) {
        this.pose_y = initObj.pose_y
      }
      else {
        this.pose_y = 0.0;
      }
      if (initObj.hasOwnProperty('theta')) {
        this.theta = initObj.theta
      }
      else {
        this.theta = 0.0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type C_poseRequest
    // Serialize message field [first_x]
    bufferOffset = _serializer.float64(obj.first_x, buffer, bufferOffset);
    // Serialize message field [first_y]
    bufferOffset = _serializer.float64(obj.first_y, buffer, bufferOffset);
    // Serialize message field [first_theta]
    bufferOffset = _serializer.float64(obj.first_theta, buffer, bufferOffset);
    // Serialize message field [pose_x]
    bufferOffset = _serializer.float64(obj.pose_x, buffer, bufferOffset);
    // Serialize message field [pose_y]
    bufferOffset = _serializer.float64(obj.pose_y, buffer, bufferOffset);
    // Serialize message field [theta]
    bufferOffset = _serializer.float64(obj.theta, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type C_poseRequest
    let len;
    let data = new C_poseRequest(null);
    // Deserialize message field [first_x]
    data.first_x = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [first_y]
    data.first_y = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [first_theta]
    data.first_theta = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [pose_x]
    data.pose_x = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [pose_y]
    data.pose_y = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [theta]
    data.theta = _deserializer.float64(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 48;
  }

  static datatype() {
    // Returns string type for a service object
    return 'robot_bringup/C_poseRequest';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '396ea7b64cdb1ef902075592f5e59f9a';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    float64 first_x
    float64 first_y
    float64 first_theta
    float64 pose_x
    float64 pose_y
    float64 theta
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new C_poseRequest(null);
    if (msg.first_x !== undefined) {
      resolved.first_x = msg.first_x;
    }
    else {
      resolved.first_x = 0.0
    }

    if (msg.first_y !== undefined) {
      resolved.first_y = msg.first_y;
    }
    else {
      resolved.first_y = 0.0
    }

    if (msg.first_theta !== undefined) {
      resolved.first_theta = msg.first_theta;
    }
    else {
      resolved.first_theta = 0.0
    }

    if (msg.pose_x !== undefined) {
      resolved.pose_x = msg.pose_x;
    }
    else {
      resolved.pose_x = 0.0
    }

    if (msg.pose_y !== undefined) {
      resolved.pose_y = msg.pose_y;
    }
    else {
      resolved.pose_y = 0.0
    }

    if (msg.theta !== undefined) {
      resolved.theta = msg.theta;
    }
    else {
      resolved.theta = 0.0
    }

    return resolved;
    }
};

class C_poseResponse {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.success = null;
    }
    else {
      if (initObj.hasOwnProperty('success')) {
        this.success = initObj.success
      }
      else {
        this.success = false;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type C_poseResponse
    // Serialize message field [success]
    bufferOffset = _serializer.bool(obj.success, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type C_poseResponse
    let len;
    let data = new C_poseResponse(null);
    // Deserialize message field [success]
    data.success = _deserializer.bool(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 1;
  }

  static datatype() {
    // Returns string type for a service object
    return 'robot_bringup/C_poseResponse';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '358e233cde0c8a8bcfea4ce193f8fc15';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    bool success
    
    
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new C_poseResponse(null);
    if (msg.success !== undefined) {
      resolved.success = msg.success;
    }
    else {
      resolved.success = false
    }

    return resolved;
    }
};

module.exports = {
  Request: C_poseRequest,
  Response: C_poseResponse,
  md5sum() { return '2f22163a745451a014ff2d641818d761'; },
  datatype() { return 'robot_bringup/C_pose'; }
};
